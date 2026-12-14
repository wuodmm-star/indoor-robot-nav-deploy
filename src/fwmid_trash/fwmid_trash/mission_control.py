"""Ordered manual patrol and bounded obstacle recovery on existing Nav2 interfaces."""
import json
import math
from pathlib import Path
import time

import numpy as np
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String

from .patrol_tasks import TrashQueue, atomic_json, inside, validate_plan
from .task_priority import TaskPriorityChanged


class MissionControl:
    def init_mission(self, callback_group):
        self.manual_patrol_bt = str(Path(get_package_share_directory("fwmid_trash"))/"config/manual_patrol_free2d.xml")
        self.mission_file = Path.home()/'.ros/fwmid_trash/waypoint_mission.json'
        self.tasks = TrashQueue(str(Path.home()/'.ros/fwmid_trash/trash_queue.json'))
        self.mission = dict(enabled=False, waypoints=[], next_index=0)
        try:
            saved = json.loads(self.mission_file.read_text())
            if saved.get('enabled'):
                checked = validate_plan(saved)
                checked.update(revision=saved.get('revision'), next_index=int(saved.get('next_index', 0)))
                self.mission = checked
                self.zone = checked['zone']; self.st['zone'] = self.zone
        except (OSError, ValueError, KeyError, TypeError):
            pass
        # 11-06（59 车）：车已经在巡逻点 mission_near_arrive_m 以内（且在操作区里）就直接算到达、不再导航。
        #   起因：点就在车脚下（9~13 cm）时 Nav2 只能原地转一点点，底盘不执行 / 来回换向被运动模式守卫拦停，10 s 判没进展、连败 3 次停巡逻。0 = 关
        self.mission_near_m = float(self.declare_parameter('mission_near_arrive_m', 0.3).value)
        self.mission_ack = None
        self.worker = None
        self.resume_requested = False
        self.pause_requested = False
        self.create_subscription(String, '/trash/mission', self.on_mission, 10, callback_group=callback_group)

    def save_mission(self):
        try:
            atomic_json(self.mission_file, self.mission)
            self.mission.pop('storage_error', None)
        except OSError as exc:
            self.mission['storage_error'] = str(exc)

    def on_mission(self, message):
        with self.lock:
            self._configure_mission(message)
        self.publish_status()

    def _configure_mission(self, message):
        request = {}
        try:
            request = json.loads(message.data)
            if self.run_flag or (self.worker and self.worker.is_alive()):
                raise ValueError('任务仍在运行或收尾，请停止后再修改路线')
            if request.get('op') == 'disable':
                candidate = dict(enabled=False, waypoints=[], next_index=0)
            elif request.get('op') == 'configure':
                candidate = dict(validate_plan(request), next_index=0)
            else:
                raise ValueError('未知巡逻计划操作')
            atomic_json(self.mission_file, candidate)
            self.mission = candidate
            if candidate.get('enabled'):
                self.zone = candidate['zone']; self.st['zone'] = self.zone
            self.mission_ack = dict(id=request.get('id'), ok=True, message='巡逻计划已保存到机器人')
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self.mission_ack = dict(id=request.get('id'), ok=False, message=str(exc))

    def mission_status(self):
        m = dict(self.mission)
        m['running'] = self.run_flag
        try:
            pose = self.robot_fresh()
            m['current_inside'] = inside(self.zone, pose[0], pose[1])
        except Exception:
            m['current_inside'] = None
        return m

    def observe_tasks(self, tracks):
        for tr in tracks:
            if not self.known((tr.x, tr.y)):
                self.tasks.observe(tr.x, tr.y, tr.label, tr.score, self.look_only)

    def reject_task(self, x, y, reason):
        q = self.tasks.near(x, y)
        if q and q['status'] not in self.tasks.TERMINAL:
            self.tasks.update(q['id'], status='rejected', reason=reason)

    def clear_missing_task(self, q):
        self.tasks.update(q['id'], status='cleared', reason='已到达复查站位，连续 3 次新识别未发现目标', cleared_at=time.time())
        # Keep the queue audit record, but allow a genuinely new observation here later.
        self.st['failed'] = [p for p in self.st['failed'] if math.hypot(p['x']-q['x'], p['y']-q['y']) >= .35]
        self.tracks = [tr for tr in getattr(self, 'tracks', []) if math.hypot(tr.x-q['x'], tr.y-q['y']) >= .35]
        self.wrist_pending = None
        self.set('PATROL', '目标 %s：到达后连续 3 次识别未发现，已清除地图目标' % q['id'])
        self.publish_status()

    def reject_outside_target(self, q, tgt):
        if self.in_zone(float(tgt[0]), float(tgt[1]), 0.0):
            return False
        self.tasks.update(q['id'], status='rejected', reason='目标在巡逻边界外，严格区域限制')
        self.st['target'] = None
        self.wrist_pending = None
        if getattr(self, 'dog_detection', False):
            self.dog_finish_task(q['id'], 'outside')
        self.set('PATROL', '目标 %s 在巡逻边界外，已拒绝抓取' % q['id'])
        self.publish_status()
        return True

    def defer_target_review(self,q,reason,attempts=None):
        """Navigation/observation failures are not failed grasps or empty frames."""
        current=self.tasks.get(q['id']) or q
        detail=getattr(self,'station_report',None) or {}
        error=detail.get('error')
        self.tasks.update(q['id'],status='retry',
            attempts=current['attempts'] if attempts is None else attempts,
            review_failures=current.get('review_failures',0)+1,
            review_after=time.time()+15.,
            reason=reason+('：'+error if error else '')+'；保留目标，未计入抓取失败/未发现次数')
        self.publish_status()

    def nearest_queued_task(self, pose, exclude=()):
        candidates=[]
        for q in self.tasks.pending():
            if q['id'] in exclude or q['attempts'] >= 3 or time.time() < q.get('review_after',0.):
                continue
            x,y=float(q['x']),float(q['y'])
            if math.isfinite(x) and math.isfinite(y) and self.in_zone(x,y,0.0):
                candidates.append((math.hypot(x-pose[0],y-pose[1]),q['id'],q))
        return min(candidates,key=lambda v:(v[0],v[1]))[2] if candidates else None

    def guard_nearest_approach(self, pose):
        # Called by the motion worker, never by the perception callback. Raising
        # here unwinds through action cancellation / station zero before dispatch.
        if (not getattr(self,'dog_detection',False) or not self.run_flag
                or self.pause_requested or self.look_only or not self.wrist_ready()
                or self.st.get('state') not in ('FOUND','APPROACH','PATROL')):
            return
        current=self.tasks.get(getattr(self,'dog_selected_task_id',None))
        if not current or current['status'] in self.tasks.TERMINAL:return
        excluded=set(getattr(self,'_queue_pass_visited',()))|{current['id']}
        near=self.nearest_queued_task(pose,excluded)
        if near is None:return
        old_distance=math.hypot(current['x']-pose[0],current['y']-pose[1])
        new_distance=math.hypot(near['x']-pose[0],near['y']-pose[1])
        # 15 cm hysteresis prevents target switching on centimetre-scale noise.
        if new_distance + .15 < old_distance:
            raise TaskPriorityChanged('优先近处目标 #%s %.2fm，原目标 #%s %.2fm 保留队列' %
                                      (near['id'],new_distance,current['id'],old_distance))

    def handle_target(self, tgt, here=False, cand=None, reacquired=False, task_id=None):
        if not self.run_flag or self.look_only or self.pause_requested:return 'stopped'
        if not getattr(self,'dog_detection',False):
            return self._handle_target_selected(tgt,here,cand,reacquired,task_id)
        ident=task_id or getattr(self,'dog_selected_task_id',None)
        q=self.tasks.get(ident) if ident else None
        if q is None:
            q=self.tasks.observe(float(tgt[0]),float(tgt[1]),(self.st.get('target') or {}).get('label','?'))
        return self.run_nearest_queue((q['id'],tgt,here,cand,reacquired))

    def _handle_target_selected(self, tgt, here=False, cand=None, reacquired=False, task_id=None):
        if not self.run_flag or self.look_only:
            return 'stopped'
        label = (self.st.get('target') or {}).get('label', '?')
        ident = task_id or getattr(self, 'dog_selected_task_id', None)
        q = self.tasks.get(ident) if ident else None
        if q is None:
            q = self.tasks.observe(float(tgt[0]), float(tgt[1]), label)
        if getattr(self, 'dog_detection', False):
            self.dog_selected_task_id = q['id']
        if q['status'] in self.tasks.TERMINAL:
            self.wrist_pending = None
            return q['status']
        if self.reject_outside_target(q, tgt):
            return 'outside'
        if q['status']=='seen' and getattr(self,'quick_confirm_seen',False):
            if not self.dog_confirm_seen(q['id']):
                self.st['target']=None;self.wrist_pending=None;self.dog_selected_task_id=None
                self.publish_status()
                return 'unconfirmed' if self.run_flag and not self.pause_requested else 'stopped'
            q=self.tasks.get(q['id'])
            tgt=np.array([q['x'],q['y'],0.])
        attempts = q['attempts']
        result = 'failed'
        while self.run_flag and not self.pause_requested and attempts < 3:
            if self.reject_outside_target(q, tgt):
                return 'outside'
            attempts += 1
            self.tasks.update(q['id'], status='active', attempts=attempts, reason='处理目标')
            self.st['target'] = dict(x=float(tgt[0]), y=float(tgt[1]), label=q['label'], task_id=q['id'])
            if attempts > 1 and not reacquired:
                self.recovery_outcome = None
                seen = self.recover_target(tgt, attempts-1)
                if seen is None:
                    if self.recovery_outcome in ('localization_wait','priority_changed'):
                        attempts-=1;result=self.recovery_outcome;break
                    if not self.run_flag or self.pause_requested:
                        break
                    if self.recovery_outcome == 'missing':
                        self.clear_missing_task(q); result = 'cleared'; break
                    attempts-=1;result='review_deferred'
                    break
                tgt = seen
            reacquired = False
            if self.reject_outside_target(q, tgt):
                return 'outside'
            result = self._handle_target_once(tgt, here=here, cand=cand)
            if result in ('localization_wait','priority_changed'):
                attempts-=1
                break
            if (result == 'nothing' and getattr(self, 'station_report', {}).get('observation_recovery', {}).get('exhausted')
                    and self.run_flag and not self.pause_requested):
                self.clear_missing_task(q)
                self.tasks.update(q['id'], reason='已到有效观察位置，连续3次有效新识别未发现目标；已清除')
                result = 'cleared'
                break
            if result == 'blocked' and self.run_flag:
                attempts-=1;result='review_deferred'
                break
            break
        if result=='priority_changed':
            self.tasks.update(q['id'],status='retry',attempts=attempts,reason='让近处目标先处理，原目标保留；未消耗抓取次数')
        elif result=='review_deferred':
            self.defer_target_review(q,'接近/站位/复查未完成，等待下次回访',attempts=attempts)
        elif result=='localization_wait':
            self.tasks.update(q['id'],status='retry',attempts=attempts,reason='等待定位恢复，未消耗抓取重试次数')
        elif not self.run_flag or (self.pause_requested and result not in ('grasped', 'other', 'cleared')):
            self.tasks.update(q['id'], status='retry', reason='任务已停止，保留目标待继续')
        elif result == 'outside':
            self.tasks.update(q['id'], status='rejected', reason='近看目标未通过巡逻边界检查，拒绝抓取')
        elif result == 'cleared':
            pass
        elif result == 'grasped':
            self.tasks.update(q['id'], status='completed', reason='已抓取')
        elif result == 'other':
            self.tasks.update(q['id'], status='retry', reason='抓到旁边目标，原目标仍待处理')
        elif attempts < 3:
            self.tasks.update(q['id'], status='retry', reason='抓取未成功，等待重新导航复查：'+str(result))
        else:
            self.tasks.update(q['id'], status='failed', reason='重试上限，需检查现场' if result == 'blocked' else str(result))
            if result == 'blocked':
                self.st['failed'].append(dict(x=float(tgt[0]), y=float(tgt[1]), label=q['label'], reason='站位重试上限'))
        self.st['target'] = None; self.wrist_pending = None
        if getattr(self, 'dog_detection', False):
            self.dog_finish_task(q['id'], result)
        self.publish_status()
        return result

    def recover_target(self, tgt, attempt):
        self.recovery_outcome = None
        self.recovered_grasp_station = None
        if getattr(self, 'station_alignment', False):
            aligned = self.align_target(tgt, attempt=attempt+1,
                                        force=not (getattr(self,'observe_recovery_enabled',False)
                                                   and getattr(self,'direct_pick_first',False)))
            if aligned is not None:
                if getattr(self,'observe_recovery_enabled',False):
                    self.keep_recovered_station(aligned)
                return aligned[0]
            if self.align_outcome in ('localization_wait','priority_changed'):
                self.recovery_outcome=self.align_outcome
                return None
            if (self.align_outcome=='nothing' and getattr(self,'station_report',{}).get('observation_recovery',{}).get('exhausted')
                    and self.run_flag and not self.pause_requested):
                self.recovery_outcome='missing'
                return None
            # Only an actually reached, verified grasp/view station can support
            # "three misses => absent". A pre-planning reacquisition failure may
            # simply mean the object is outside the camera's current view.
            arrived = getattr(self, 'station_report', {}).get('arrived', False)
            if self.align_outcome == 'lost' and arrived and self.run_flag and not self.pause_requested:
                seen = self.wrist_recheck(tgt, misses_required=3)
                if seen is not None:
                    return seen
                if self.wrist_recheck_misses >= 3:
                    self.recovery_outcome = 'missing'
            return None
        # Keep all original collision checks. Never move a holding/busy arm to retry a pick.
        if not self.run_flag or self.pause_requested or self.holding or not self.wrist_ready() or not self.arm_home_or_stop('避障重试前'):
            return None
        try:
            rx, ry, _ = self.robot_fresh()
        except Exception:
            return None
        bearing = math.atan2(ry-tgt[1], rx-tgt[0])
        # Alternate sides, using the footprint cost and Nav2 planning for the actual route.
        offsets = (45, -45, 90, -90, 0) if attempt == 1 else (-45, 90, -90, 135, -135)
        options = []
        for degrees in offsets:
            angle = bearing + math.radians(degrees)
            x, y = float(tgt[0]+self.grasp_x*math.cos(angle)), float(tgt[1]+self.grasp_x*math.sin(angle))
            yaw = math.atan2(tgt[1]-y, tgt[0]-x)
            if inside(self.zone, x, y) and self.footprint_cost(x, y, yaw) < 99:
                options.append((x, y, yaw))
        if not options:
            return None
        x, y, yaw = options[0]
        self.set('APPROACH', '避障重试 %d/2：导航到目标旁安全站位，抵达后重新识别' % attempt)
        goal = NavigateToPose.Goal(); goal.pose = self.pose(x, y, yaw)
        if not self.run_action(self.nav, goal, 90) or not self.run_flag:
            return None
        try:
            pose = self.robot_fresh()
            if math.hypot(pose[0]-x, pose[1]-y) > .4 or abs(math.atan2(math.sin(pose[2]-yaw), math.cos(pose[2]-yaw))) > math.radians(20):
                return None
        except Exception:
            return None
        self.settle_pose(timeout=2.0, gap=.3)
        self.set('APPROACH', '绕行已到位，重新确认同一垃圾后再抓')
        seen = self.wrist_recheck(tgt, misses_required=3)
        if seen is None and self.run_flag and not self.pause_requested and self.wrist_ready() and self.wrist_recheck_misses >= 3:
            try:
                pose = self.robot_fresh()
                if math.hypot(pose[0]-x, pose[1]-y) <= .4 and abs(math.atan2(math.sin(pose[2]-yaw), math.cos(pose[2]-yaw))) <= math.radians(20):
                    self.recovery_outcome = 'missing'
            except Exception:
                pass
        return seen

    def drain_tasks(self):
        return self.run_nearest_queue()

    def run_nearest_queue(self, initial=None):
        if self.look_only or not self.run_flag or self.pause_requested:return 'stopped'
        visited=set();self._queue_pass_visited=visited
        result='nothing';switches=0
        try:
            while self.run_flag and not self.pause_requested:
                # Always recompute from fresh TF after every task / cancelled approach.
                try:pose=self.robot_fresh(max_age=.5)
                except Exception:
                    return 'localization_wait'
                for pending in self.tasks.pending():
                    if self.reject_outside_target(pending,(pending['x'],pending['y'])):continue
                    if pending['attempts']>=3:
                        self.tasks.update(pending['id'],status='failed',reason='达到重试上限')
                q=self.nearest_queued_task(pose,visited)
                original=self.tasks.get(initial[0]) if initial else None
                if (original and original['id'] not in visited
                        and original['status']=='seen' and self.in_zone(original['x'],original['y'],0.0)):
                    if q is None or math.hypot(original['x']-pose[0],original['y']-pose[1]) < math.hypot(q['x']-pose[0],q['y']-pose[1]):q=original
                if q is None:break
                ident=q['id'];visited.add(ident)
                if getattr(self,'dog_detection',False):self.dog_selected_task_id=ident
                self.st['target']=dict(x=q['x'],y=q['y'],label=q['label'],task_id=ident)
                if initial and ident==initial[0]:
                    _,tgt,here,cand,reacquired=initial;initial=None
                    result=self._handle_target_selected(tgt,here,cand,reacquired,ident)
                else:
                    tgt=np.array([q['x'],q['y'],0.])
                    self.recovery_outcome=None
                    seen=self.recover_target(tgt,1)
                    if seen is None:
                        result=self.recovery_outcome or 'review_deferred'
                        if result=='missing':self.clear_missing_task(q)
                        elif result=='localization_wait':
                            self.tasks.update(ident,status='retry',reason='等待定位恢复，未消耗抓取次数')
                        elif result=='priority_changed':
                            self.tasks.update(ident,status='retry',reason='让近处目标先处理，原目标保留')
                        elif self.run_flag and not self.pause_requested:
                            self.defer_target_review(q,'本次回访未完成，等待后续巡逻点再接近')
                        if getattr(self,'dog_detection',False):self.dog_finish_task(ident,result)
                        self.st['target']=None;self.wrist_pending=None
                    else:
                        result=self._handle_target_selected(seen,reacquired=True,task_id=ident)
                if result=='priority_changed':
                    visited.discard(ident);switches+=1
                    if switches>=32:
                        self.pause_requested=True;self.run_flag=False
                        self.set('PAUSED','目标优先级连续变化，已停止并保留队列');break
                    continue
                if result in ('localization_wait','stopped'):break
            return result
        finally:
            self._queue_pass_visited=set()
            self.publish_status()

    def pause_checkpoint(self):
        if self.pause_requested:
            self.run_flag = False
            self.set('PAUSED', '已暂停，巡逻点与待抓队列保留；继续从未完成的点开始')
            self.save_mission()
        return not self.run_flag

    def run_manual_patrol(self):
        if not Path(self.manual_patrol_bt).is_file():
            self.set("FAILED", "点巡逻的非圆弧导航文件缺失，停止任务；不退回圆弧规划")
            self.run_flag = False
            return
        points = self.mission['waypoints']
        if not self.wait_localized():
            self.set('FAILED', '定位不可用，不能判断是否在巡逻区域内'); self.run_flag = False; return
        rx, ry, _ = self.robot_fresh()
        in_area = inside(self.zone, rx, ry)
        self.mission['start_pose'] = [rx, ry]
        self.mission['started_inside'] = in_area
        self.set('PATROL', '当前位置%s巡逻区域：%s，按点击顺序经过 %d 个点' % (
            '在' if in_area else '不在', '从当前位置开始' if in_area else '先导航到首个区域内巡逻点', len(points)))
        start = self.mission.get('next_index', 0)
        for index in range(start, len(points)):
            if self.pause_checkpoint():
                return
            x, y = points[index]
            self.mission['next_index'] = index; self.save_mission()
            self.st['lane'] = [index+1, len(points)]
            failures = 0
            while self.run_flag:
                if self.pause_checkpoint():
                    return
                if not self.wait_localized():
                    self.set('FAILED', '定位丢失，保留当前巡逻点'); self.run_flag = False; return
                rx, ry, _ = self.robot_fresh()
                in_area = inside(self.zone, rx, ry)
                near_m, dist = float(getattr(self, 'mission_near_m', 0.3)), math.hypot(x-rx, y-ry)
                if in_area and near_m > 0 and dist <= near_m:
                    self.set('PATROL', '已在巡逻点 %d/%d 附近（%.0f cm，≤ %.0f cm 直接算到达），检查待抓队列' % (
                        index+1, len(points), dist*100, near_m*100))
                    self.drain_tasks(); break
                yaw = math.atan2(y-ry, x-rx)
                goal = NavigateToPose.Goal(); goal.pose = self.pose(x, y, yaw)
                goal.behavior_tree = self.manual_patrol_bt
                found = []
                def watch():
                    if self.look_only:
                        self.wrist_watch(); return False
                    if not inside(self.zone, *self.robot_fresh()[:2]):
                        return False
                    target = self.wrist_watch()
                    if target is not None:
                        found.append(target); return True
                    return False
                self.set('PATROL', '%s第 %d/%d 个巡逻点 (%.2f, %.2f)' % (
                    '非圆弧导航到' if in_area else '非圆弧入区，导航到', index+1, len(points), x, y))
                ok = self.run_action(self.nav, goal, 150, until=watch)
                if self.pause_checkpoint():
                    return
                if found:
                    if self.wrist_pending:
                        self.st['target'] = dict(x=float(found[0][0]), y=float(found[0][1]), label=self.wrist_pending[2])
                    self.handle_target(found[0]); continue
                try:
                    rx, ry, _ = self.robot_fresh()
                    arrived = ok is True and inside(self.zone, rx, ry) and math.hypot(x-rx, y-ry) <= .4
                except Exception:
                    arrived = False
                if arrived:
                    self.set('PATROL', '已到巡逻点 %d/%d，检查待抓队列' % (index+1, len(points)))
                    self.drain_tasks(); break
                failures += 1
                if failures >= 3:
                    self.set('FAILED', '巡逻点 %d 连续 3 次未到达，保留点位和队列；排障后可继续' % (index+1))
                    self.run_flag = False; return
                self.set('PATROL', '巡逻点 %d 导航/避障中断，重新规划到同一个点（%d/3）' % (index+1, failures))
            if self.run_flag:
                self.mission['next_index'] = index+1; self.save_mission()
        # Bounded final retries; never report all work done while pending targets remain.
        for _ in range(3):
            if not self.tasks.pending() or not self.run_flag:
                break
            before=[(q['id'],q['status'],q['attempts']) for q in self.tasks.pending()]
            self.drain_tasks()
            after=[(q['id'],q['status'],q['attempts']) for q in self.tasks.pending()]
            if after==before:break  # Do not burn repeated route retries at one unchanged pose.
        if self.tasks.pending() and self.run_flag and not self.pause_requested:
            self.pause_requested=True;self.run_flag=False
            self.save_mission()
            self.set('PAUSED','巡逻点已走完，仍有 %d 个目标待回访；队列保留，继续后优先复查' % len(self.tasks.pending()))
            return
        self.pause_checkpoint()
