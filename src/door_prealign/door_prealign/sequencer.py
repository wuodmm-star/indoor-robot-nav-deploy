"""窄门通过 v2 分步执行器（2026-10-16 实车失败后重写，exec_mode=v2）

每扇门按顺序做下面几步，每一步都看车【此刻】在门坐标系里的位置（沿门轴 s、横偏 e、车头偏角 h）再决定：
  1. 掉头      车头偏离摆正点方向 > pre_spin → Nav2 Spin 原地转过去（查过转身空间）
  2. 到摆正点  Nav2 导航到门前摆正点；越过摆正线且 |e| ≤ stage_lat_tol 就叫停。
              没判到达也没关系：只要车停在门前合理范围（门前 0.35~2.2 m、|e| ≤ 0.6 m），照样往下做
  3. 转正      |h| > head_ok → Spin 转到门轴
  4. 修横偏    |e| > lat_ok：
                 crab   用横移（lateral_shift 行为，底盘蟹行档）直接平移 −e
                 zigzag 斜着转 θ → 直开 d=|e|/sinθ → 转回门轴（只用原地转和直开，都不靠细小转向修正；
                        前方空间不够先后退）
              最多 max_center_iters 轮
  5. 直穿      DriveOnHeading 沿门轴直开到出门点（带碰撞检查）。不让 MPPI 在门里修正
  6. 下一扇门 / 最后导航到目标
任何一步失败 → 退回 Nav2 多点导航 [出门点, 目标]（= v1 第二段），再不行退回普通导航。
为什么：实车底盘行驶中 |w| < 2°/s、|v| < ~0.012 m/s 的指令不执行（死区），MPPI 在门前的小修正全被吃掉
（10-16 实车：斜 30° 卡门、摆正点附近 10 s 不动判"没进展"）。原地转和直开这两种动作底盘执行得很准。
"""
import math

import rclpy

from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateThroughPoses, NavigateToPose, Spin


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DoorSequencer:
    def __init__(self, node):
        self.n = node
        p = lambda k, d: node.declare_parameter(k, d).value
        self.lateral_mode = str(p("lateral_mode", "zigzag"))       # zigzag / crab / none
        self.lat_ok = float(p("lat_ok", 0.04))                     # 横偏小于这个不修（m）；门 0.81、车 0.57 → 每边 12 cm
        self.head_ok = math.radians(float(p("head_ok_deg", 2.5)))  # 车头偏角小于这个不转
        self.through_speed = float(p("through_speed", 0.18))       # 直穿速度（m/s）
        self.center_speed = float(p("center_speed", 0.10))         # 修横偏时直开 / 横移速度
        self.back_speed = max(0.03, float(p("back_speed", 0.08)))   # 修横偏时直退速度（m/s）
        self.zig_min = math.radians(float(p("zig_min_deg", 15.0)))
        self.zig_max = math.radians(float(p("zig_max_deg", 40.0)))
        self.zig_ref = float(p("zig_ref", 0.5))                    # θ = atan(|e| / zig_ref)，夹在 [min, max]
        self.front_room = float(p("front_room", 0.35))             # 修横偏后车头离门洞入口至少留这么多（m）
        self.max_center_iters = int(p("max_center_iters", 2))
        self.half_len = float(p("half_length", 0.365))             # 车中心到车头（m）（10-27 车身 0.73 长）
        self.settle = float(p("settle_s", 0.5))                    # 每个动作后等这么久再量位姿（定位滞后 0.2~0.7 s + 刹车 0.28 s）
        # v2.1 提速：到摆正线时已基本对正 → 不停车，直接接 AxisDrive 边走边修
        self.fly_lat = float(p("fly_lat_max", 0.12))
        self.fly_head = math.radians(float(p("fly_head_max_deg", 15.0)))
        self.spin_settle = float(p("spin_settle_s", 0.9))          # 原地转后等久一点再量（车头角对后面斜开距离最敏感）
        # v2.1b：摆正点目标已朝门轴（stage_heading=axis），不在"越线"时叫停，让 Nav2 开完这段、自己转正回到门轴线
        # （10-16 本机仿真：去程从南边拐进门，越线时还在转弯途中，横偏 25 cm、斜 27° → 多修一轮 15~20 s）
        self.stop_at_line = bool(p("stage_stop_at_line", True))      # 10-16 试过 False：Nav2 到终点只到 15 cm 内，横偏照样 17 cm，还更慢
        self.max_steps = int(p("max_align_steps", 4))              # 一扇门里 转正/修横偏 最多做几轮
        self.energy_lambda = float(p("energy_lambda", 0.4))        # 能量最小：1 rad 原地转 ≈ 0.4 m 平移（转 0.3 rad/s、开 0.1~0.18 m/s）
        self.energy_start = float(p("energy_start", 0.1))          # 每次起停（起转延迟 0~1.5 s、刹车 0.28 s）≈ 0.1 m
        self.spin_ac = node.spin_ac
        self.drive_ac = node.drive_ac
        self.backup_ac = node.backup_ac
        from rclpy.action import ActionClient
        self.shift_ac = ActionClient(node, DriveOnHeading, "lateral_shift")
        self.axis_ac = ActionClient(node, DriveOnHeading, "axis_drive")      # fwmid_behaviors/AxisDrive：沿门轴直行 + 修方向
        self.obs_off_max = float(p("obs_offset_max", 0.08))
        self.axis_h_max = math.radians(float(p("axis_h_max_deg", 12.0)))   # = AxisDrive h_max_deg
        self.lat_allow_max = float(p("lat_allow_max", 0.12))       # 离门够远时边走边修的横偏上限；= through_lat 即关（10-17 v2.4 配 1.6 m 摆正点试过 0.25，负结果）        # v2.3：实时门洞中线和地图门中线最多差这么多才采用
        self.lat_allow_geo = bool(p("lat_allow_geo", False))           # 10-17 v2.5b：边走边修的横偏上限按离门距离算（False = v2.3/v2.5）。
        # 试过（Gazebo 9 次 8/9 vs v2.5 9/9；本机侧门慢 9 s、进门斜 7°→1°）：好处没测出来，默认关，留给用户定
        self.axis_eff = float(p("axis_eff", 0.7))                       # 斜进斜出的折扣（AxisDrive 先转到斜角、再转回来）
        self.through_lat = float(p("through_lat_max", 0.12))       # 10-16：0.20 时去程带 16 cm 横偏直穿，进门还偏 7 cm、斜 8°（门有效宽可能只有 0.71~0.76）       # 直穿前横偏 ≤ 这个、车头偏 ≤ 2×head_ok 就走（AxisDrive 会边走边修）
        self.job = None
        # 原地转会多转一点（定位滞后 + 刹车延迟）：每次量实际转了多少，学一个"提前量"，下次少转这么多
        self.spin_lead = math.radians(float(p("spin_lead_init_deg", 3.0)))
        self.spin_lead_max = math.radians(float(p("spin_lead_max_deg", 12.0)))

    # ---------- 对外 ----------
    def start(self, goal, doors):
        """doors: [dict(stage=(sx,sy), app, axis, center=(cx,cy), exit=(ex,ey), nav_goal=(vx,vy,yaw))]"""
        self.job = dict(goal=goal, doors=doors, k=0, center_iter=0, tries=0)
        self.log("v2：路线上 %d 扇窄门，逐扇处理" % len(doors))
        self.next_door()

    def cancel(self):
        self.job = None

    # ---------- 工具 ----------
    def log(self, s, warn=False):
        # rclpy：同一行代码不能时而 info 时而 warn（"Logger severity cannot be changed between calls" 直接让节点崩）
        if warn:
            self.n.get_logger().warning(s)
        else:
            self.n.get_logger().info(s)

    def alive(self, job):
        return job is not None and job is self.job and job["goal"] is self.n.pending

    def door_coords(self, d, avg=True):
        """车此刻在门坐标系里：s 沿门轴（负 = 门前，0 = 门洞入口），e 横偏（左正，相对【实时看到的门洞中线】，看不到就用地图门中线），h 车头偏角"""
        x, y, yaw = self.n.robot_pose(avg=avg)                  # 停稳后多帧平均，压定位噪声（实车/仿真 ±1.5 cm）
        ux, uy = math.cos(d["axis"]), math.sin(d["axis"])
        dx, dy = x - d["center"][0], y - d["center"][1]
        e = -dx * uy + dy * ux
        off = self.opening_offset(d)
        if off is not None:
            d["obs_offset"] = off
            e -= off
        return dx * ux + dy * uy, e, wrap(yaw - d["axis"])

    def opening_offset(self, d):
        """局部代价地图（odom 系）里门洞的实际中线，相对地图门中线的横向偏移（左正，m）；门洞两侧都看到才算，否则 None"""
        m = self.n.local_costmap
        if m is None:
            return None
        try:
            t = self.n.tf.lookup_transform(m.header.frame_id, "map", rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        tx, ty = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation; a = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ca, sa = math.cos(a), math.sin(a)
        r, ox, oy, W, H = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, m.info.width, m.info.height
        data = m.data
        ux, uy = math.cos(d["axis"]), math.sin(d["axis"]); nx, ny = -uy, ux
        cx, cy = d["center"]
        centers = []
        # 横截面取在门洞那一段（入口到出口之间）；10-16 Gazebo：入口算在门框外 0.18 m，原来固定取入口后 5/12/20 cm 量到旁边的墙 → 偏 8 cm
        L = 0.3
        if d.get("exit_center") is not None:
            L = max(0.05, (d["exit_center"][0] - d["center"][0]) * ux + (d["exit_center"][1] - d["center"][1]) * uy)
        svs = [L / 2] if L < 0.25 else [0.1 + (L - 0.2) * k / 3 for k in range(4)]
        w_door = d.get("width", 0.8)
        for sv in svs:                                               # 门洞里几道横截面
            edge = {}
            for sign in (1, -1):
                for k in range(1, 70):                               # 往两边每 1 cm 找第一个致命格（最远 0.7 m）
                    tt = sign * k * 0.01
                    mx, my = cx + sv * ux + tt * nx, cy + sv * uy + tt * ny
                    px, py = tx + ca * mx - sa * my, ty + sa * mx + ca * my
                    i, j = int((py - oy) / r), int((px - ox) / r)
                    if not (0 <= i < H and 0 <= j < W):
                        break
                    if data[i * W + j] >= 100:
                        edge[sign] = tt
                        break
            if 1 in edge and -1 in edge and w_door - 0.15 < edge[1] - edge[-1] < w_door + 0.15:   # 宽度和门对得上的截面才算
                centers.append((edge[1] + edge[-1]) / 2)
            d.setdefault("obs_dbg", []).append("s%.2f:%s/%s" % (sv, "%.2f" % edge[-1] if -1 in edge else "-", "%.2f" % edge[1] if 1 in edge else "-"))
        if not centers:
            return None
        off = sum(centers) / len(centers)
        if abs(off) > self.obs_off_max:                              # 偏太多多半是门口有人/东西，不信，用地图门中线
            d.setdefault("obs_dbg", []).append("偏%+.0fmm超限不用" % (off * 1000))
            return None
        return off

    def act(self, ac, goal_msg, done, job, what, settle=None):
        """发一个 Nav2 动作，结果回调 done(succeeded)（等 settle 秒再回调）；中途换了目标就作废"""
        settle = self.settle if settle is None else settle
        if not ac.wait_for_server(timeout_sec=2.0):
            self.log("%s：动作服务不可用" % what, warn=True)
            return done(False)

        def on_result(r, gh):
            if not self.alive(job) or self.n.external_cancel(gh, r.result().status):
                return
            ok = r.result().status == GoalStatus.STATUS_SUCCEEDED
            if settle <= 0:
                return done(ok)
            self.n.later(settle, lambda: done(ok) if self.alive(job) else None)

        def on_accept(f):
            gh = f.result()
            if not self.alive(job):
                if gh.accepted:
                    self.n.cancel_own(gh)
                return
            if not gh.accepted:
                self.log("%s：被拒绝" % what, warn=True)
                return done(False)
            self.n.active = gh
            gh.get_result_async().add_done_callback(lambda r: on_result(r, gh))
        ac.send_goal_async(goal_msg).add_done_callback(on_accept)

    def spin_to(self, yaw_abs, done, job, what):
        _, _, yaw0 = self.n.robot_pose()
        d = wrap(yaw_abs - yaw0)
        if abs(d) <= self.head_ok:
            return done(True)
        lead = min(self.spin_lead, 0.5 * abs(d))
        cmd = d - math.copysign(lead, d)
        g = Spin.Goal()
        g.target_yaw = float(cmd)
        g.time_allowance.sec = 40
        self.log("%s：原地转 %.0f°（指令 %.0f°，提前量 %.1f°）" % (what, math.degrees(d), math.degrees(cmd), math.degrees(lead)))

        def learn(ok):
            if ok:
                try:
                    _, _, yaw1 = self.n.robot_pose()
                    over = (wrap(yaw1 - yaw0) - cmd) * math.copysign(1.0, d)     # 比指令多转了多少（同向为正）
                    self.spin_lead = min(self.spin_lead_max, max(0.0, 0.6 * self.spin_lead + 0.4 * over))
                except Exception:  # noqa: BLE001
                    pass
            done(ok)
        self.act(self.spin_ac, g, learn, job, what, settle=self.spin_settle)

    def drive(self, dist, speed, done, job, what):
        if dist < 0.01:
            return done(True)
        g = DriveOnHeading.Goal()
        g.target.x, g.speed = float(dist), float(speed)
        g.time_allowance.sec = int(10 + dist / max(speed, 0.02) * 3)
        self.log("%s：直开 %.2f m" % (what, dist))
        self.act(self.drive_ac, g, done, job, what)

    def back(self, dist, done, job, what):
        if dist < 0.01:
            return done(True)
        g = BackUp.Goal()
        g.target.x, g.speed = float(-dist), -self.back_speed
        g.time_allowance.sec = int(10 + dist / self.back_speed * 3)
        self.log("%s：后退 %.2f m" % (what, dist))
        self.act(self.backup_ac, g, done, job, what)

    # ---------- 每扇门 ----------
    def next_door(self):
        job = self.job
        if not self.alive(job):
            return
        if job["k"] >= len(job["doors"]):
            return self.final_nav(job)
        job["center_iter"], job["tries"] = 0, 0
        d = job["doors"][job["k"]]
        # 1 掉头
        x, y, yaw = self.n.robot_pose()
        want = math.atan2(d["stage"][1] - y, d["stage"][0] - x)
        if math.hypot(d["stage"][0] - x, d["stage"][1] - y) <= 0.5:
            want = d["axis"]        # 10-17：离摆正点很近时朝门轴转（Gazebo BACK 起点离摆正点 0.45 m、车头背着门，原来不掉头 → Nav2 原地磨蹭 10 s 判"没进展"）
        if abs(wrap(want - yaw)) > self.n.pre_spin and self.n.rotation_clear(x, y, yaw, want):
            self.log("门 %d：车头偏摆正点 %.0f°，先原地转过去" % (job["k"] + 1, math.degrees(wrap(want - yaw))))
            return self.spin_to(want, lambda ok: self.stage_nav(job), job, "掉头")
        self.stage_nav(job)

    def stage_nav(self, job):
        if not self.alive(job):
            return
        d = job["doors"][job["k"]]
        g = NavigateToPose.Goal()
        g.pose = self.n.pose(*d["nav_goal"], job["goal"].header.stamp)
        g.behavior_tree = self.n.stage_bt_file()
        self.log("门 %d 第 1 步：到门前摆正点 (%.2f, %.2f)" % (job["k"] + 1, d["stage"][0], d["stage"][1]))
        if self.stop_at_line:
            self.n.watch = (job["goal"], ("v2", job["k"]), d["stage"][0], d["stage"][1], d["app"])
            self.n.watch_warned = False
        self.act(self.n.nav_ac, g, lambda ok: self.at_line(job), job, "到摆正点", settle=0.0)

    def at_line(self, job):
        """到摆正线（越线叫停 / Nav2 到达）：已基本对正就不停车直接直穿，否则停稳量位姿再处理"""
        if not self.alive(job):
            return
        self.n.watch = None
        d = job["doors"][job["k"]]
        s, e, h = self.door_coords(d, avg=False)
        lat_fly = min(self.fly_lat, self.lat_allow(s)) if self.lat_allow_geo else max(self.fly_lat, self.lat_allow(s))
        if (-2.2 <= s <= -0.5 and abs(e) <= lat_fly and abs(h) <= self.fly_head
                and self.lateral_mode != "none" and self.axis_ac.server_is_ready()):
            self.log("门 %d：到摆正线时横偏 %+.0f cm、车头偏 %+.0f°，不停车直接直穿" % (job["k"] + 1, e * 100, math.degrees(h)))
            return self.through(job, fly=True)
        self.n.later(self.settle, lambda: self.after_stage(job) if self.alive(job) else None)

    def after_stage(self, job):
        if not self.alive(job):
            return
        d = job["doors"][job["k"]]
        s, e, h = self.door_coords(d)
        self.log("门 %d：停在门前 %.2f m、横偏 %+.0f cm、车头偏 %+.0f°" % (job["k"] + 1, -s, e * 100, math.degrees(h)))
        if not (-2.2 <= s <= -0.35 and abs(e) <= 0.6):
            job["tries"] += 1
            if job["tries"] <= 1:
                self.log("门 %d：位置不在门前合理范围，再去一次摆正点" % (job["k"] + 1), warn=True)
                return self.stage_nav(job)
            return self.fallback(job, "到不了门前摆正点")
        self.center(job)

    def lat_allow(self, s):
        """AxisDrive 边走边修最多修多少横偏——车中心到 s≈−0.17（车头碰门框前沿）之前要修完，按最大斜开角 axis_h_max 斜走、
        再留 0.3 m 收敛，斜进斜出打个折 axis_eff；进门时还能剩 lat_ok：lat_ok + (−s − 0.47)·tan(h_max)·axis_eff，上限 lat_allow_max。
        10-17 v2.5b：原来下限是 through_lat（0.12）——修完横偏离门只剩 0.72 m 时还偏 12 cm 也放行，按几何只修得了 5 cm，
        Gazebo OUT 车头蹭门框被挡、退回 Nav2 也没过去。现在离门近就少放（1.2 m 处仍是 0.12，和原来一样）"""
        if self.lat_allow_geo:
            return min(self.lat_allow_max, self.lat_ok + max(0.0, -s - 0.47) * math.tan(self.axis_h_max) * self.axis_eff)
        return min(self.lat_allow_max, max(self.through_lat, (-s - 0.47) * math.tan(self.axis_h_max)))

    def align(self, job):
        d = job["doors"][job["k"]]
        self.spin_to(d["axis"], lambda ok: self.center(job) if ok else self.fallback(job, "转正失败"), job, "转正")
        return None

    def center(self, job):
        if not self.alive(job):
            return
        d = job["doors"][job["k"]]
        s_, e, h = self.door_coords(d)
        job["center_iter"] += 1
        if job["center_iter"] > self.max_steps:
            if abs(e) <= 2 * self.lat_ok and abs(h) <= 2 * self.head_ok:
                return self.through(job)
            return self.fallback(job, "转正/修横偏 %d 轮仍不到位（横偏 %.0f cm、偏 %.1f°）" % (self.max_steps, e * 100, math.degrees(h)))
        if abs(e) <= self.lat_ok or self.lateral_mode == "none":
            if abs(h) > self.head_ok:
                return self.align(job)
            return self.through(job)
        if abs(e) <= self.lat_allow(s_) and self.axis_ac.server_is_ready():
            if abs(h) > 2 * self.head_ok:
                return self.align(job)
            return self.through(job)                                     # 小横偏交给 AxisDrive 边走边修，不再斜转
        # 要斜转修横偏：直接从现在的朝向转到斜转角（不先转正，省一次原地转 ~4 s）
        if self.lateral_mode == "crab":
            g = DriveOnHeading.Goal()
            g.target.x, g.target.y, g.speed = 0.0, float(-e), float(self.center_speed)
            g.time_allowance.sec = int(10 + abs(e) / max(self.center_speed, 0.02) * 3)
            self.log("门 %d 修横偏：横移 %+.0f cm" % (job["k"] + 1, -e * 100))
            return self.act(self.shift_ac, g, lambda ok: self.center(job) if ok else self.fallback(job, "横移失败"),
                            job, "横移")
        # 能量最小原则（2026-10-16 用户提）：几种修横偏做法各算"能量" = 平移距离 + λ·原地转角 + 每次起停的代价，挑最小且可行的
        #   direct  顺着现在的车头方向直开/直退 d = −e/sin(h)（车头和门轴夹角大时最省，比如侧门停车时车头还朝走廊）
        #   forward 斜转 θ 往前开（前方要有空间）
        #   reverse 反向斜转 θ 往后退（退了还要再开回来：平移算 2 倍）
        lam, start_cost = self.energy_lambda, self.energy_start
        room = -self.front_room - (s_ + self.half_len)                  # 车头还能往前走多少（沿门轴）
        side = -1.0 if e > 0 else 1.0                                    # 往哪边挪（e > 0 偏左 → 往右）
        th = min(self.zig_max, max(self.zig_min, math.atan2(abs(e), self.zig_ref)))
        opts = []
        if abs(math.sin(h)) >= math.sin(math.radians(20)):
            dd = -e / math.sin(h)                                        # 有符号：正 = 往前开
            if abs(dd) <= 1.2 and dd * math.cos(h) <= room:
                opts.append((abs(dd) + lam * abs(h) + 2 * start_cost, "direct", dd, 0.0))
        d_zig = abs(e) / math.sin(th)
        turn_f, turn_r = side * th, -side * th
        if room >= d_zig * math.cos(th):
            opts.append((d_zig + lam * (abs(wrap(turn_f - h)) + th) + 3 * start_cost, "forward", d_zig, turn_f))
        opts.append((2 * d_zig + lam * (abs(wrap(turn_r - h)) + th) + 3 * start_cost, "reverse", d_zig, turn_r))
        energy, kind, dist0, turn = min(opts)
        self.log("门 %d 修横偏 %+.0f cm（车头偏 %+.0f°）：选能量最小的 %s（%s）" % (
            job["k"] + 1, e * 100, math.degrees(h), {"direct": "顺车头直开/直退", "forward": "斜转往前开", "reverse": "斜转往后退"}[kind],
            "，".join("%s %.2f" % (o[1], o[0]) for o in sorted(opts))))
        nxt = lambda ok2: self.align(job) if ok2 else self.fallback(job, "修横偏时被挡")
        if kind == "direct":
            return self.drive(dist0, self.center_speed, nxt, job, "直开") if dist0 > 0 else self.back(-dist0, nxt, job, "直退")
        forward = kind == "forward"

        def go(ok):
            if not ok:
                return self.fallback(job, "斜转失败")
            _, e2, h2 = self.door_coords(d)                              # 按【实际】转到的角度算要开多远
            if abs(math.sin(h2)) < math.sin(math.radians(5)) or (forward and h2 * side < 0) or (not forward and h2 * side > 0):
                return self.center(job)                                  # 转得不对（太小/反了），重来
            dist = min(1.0, abs(e2) / abs(math.sin(h2)))
            if forward:
                self.drive(dist, self.center_speed, nxt, job, "斜开")
            else:
                self.back(dist, nxt, job, "斜退")
        self.spin_to(d["axis"] + turn, go, job, "斜转")

    def through(self, job, fly=False):
        if not self.alive(job):
            return
        d = job["doors"][job["k"]]
        s, e, h = self.door_coords(d, avg=not fly)
        use_axis = self.axis_ac.wait_for_server(timeout_sec=1.0)
        if fly:
            pass
        elif use_axis:
            if abs(h) > 2 * self.head_ok or abs(e) > self.lat_allow(s):
                return self.center(job)
        elif abs(h) > self.head_ok or abs(e) > 2 * self.lat_ok:
            return self.center(job)                                      # 只有 DriveOnHeading：直开 1~2 m，斜 2.5° 以上会横漂几厘米
        ux, uy = math.cos(d["axis"]), math.sin(d["axis"])
        s_exit = (d["exit"][0] - d["center"][0]) * ux + (d["exit"][1] - d["center"][1]) * uy
        self.log("门 %d 直穿：横偏 %+.0f cm、车头偏 %+.1f°（%s），沿门轴直开到出门点" % (job["k"] + 1, e * 100, math.degrees(h),
                 "按实时门洞中线，比地图中线偏 %+.0f mm" % (d["obs_offset"] * 1000) if "obs_offset" in d else "按地图门中线"))
        self.log("  门洞截面（沿门轴 s：右边界/左边界，m）%s；门入口 (%.2f, %.2f)、出口 %s、门轴 %.1f°" % (
            " ".join(d.get("obs_dbg", [])[-8:]), d["center"][0], d["center"][1], d.get("exit_center"), math.degrees(d["axis"])))

        def done(ok):
            if not ok:
                return self.fallback(job, "直穿被挡")
            self.log("门 %d 已通过" % (job["k"] + 1))
            job["k"] += 1
            self.next_door()
        if use_axis:
            g = DriveOnHeading.Goal()
            g.target.x, g.target.y, g.target.z, g.speed = float(max(0.05, s_exit - s)), float(e), float(h), float(self.through_speed)
            g.time_allowance.sec = int(15 + (s_exit - s) / max(self.through_speed, 0.02) * 3)
            return self.act(self.axis_ac, g, done, job, "直穿")
        self.drive(max(0.0, s_exit - s), self.through_speed, done, job, "直穿")

    def final_nav(self, job):
        g = NavigateToPose.Goal()
        g.pose = job["goal"]
        self.log("所有窄门已通过，导航到目标")
        def done(ok):
            self.log("导航结束：%s" % ("成功" if ok else "失败"))
            self.n.finish_goal(job["goal"])     # 2026-10-28：清 pending，空闲后才能退订
        self.act(self.n.nav_ac, g, done, job, "到目标")

    def fallback(self, job, why):
        if not self.alive(job):
            return
        d = job["doors"][job["k"]]
        self.log("门 %d：%s → 退回 Nav2 多点导航 [出门点, 目标]" % (job["k"] + 1, why), warn=True)
        g = NavigateThroughPoses.Goal()
        g.poses = [self.n.pose(d["exit"][0], d["exit"][1], d["axis"], job["goal"].header.stamp), job["goal"]]

        def done(ok):
            self.log("导航结束：%s（退回模式）" % ("成功" if ok else "失败"))
            self.n.finish_goal(job["goal"])
        self.act(self.n.thr_ac, g, done, job, "退回导航")
