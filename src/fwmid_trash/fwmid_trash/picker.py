#!/usr/bin/env python3
# NOTE: function bodies in this file were removed for the public release;
# signatures and docstrings are kept to document the design.
"""巡视捡垃圾总控（2026-10-16，ROS2；仿真和实车共用的流程，硬件差别都在话题/动作接口后面）
流程照公司 patrol_grasp.py 的 FW-mid 用法（rml63b_newcar、--zero-grasp-only = 底盘停住臂才动）：
  巡逻（区域内往返车道，Nav2 多点）→ 车头相机连续 2 次看到同一垃圾 → 停巡逻 →
  底盘开到站位（垃圾在车身中心正前方 grasp_x，臂能抓的区域中间）→ 臂到 work0 观察位 → 腕部相机识别 + 三维定位 + 长轴方向 →
  逆解 预抓（上方 12 cm）→ 抓取 → 合爪 → 抬起 → 回 work0 → 按类别放（公司示教位：可回收 place0→1、不可回收 place2→3、有害 place4→5）→
  张爪 → 回 work0 → 继续巡逻。抓空 / 看不见 / 到不了站位：重试一次，再不行记"失败"跳过。
接口：/trash/command（String：start / stop；10-31 加 plan = 只出规划预览给网页看、车不动）、/trash/status（String JSON，1 Hz + 变化时）、/trash/gripper（String：close / open）"""
import importlib.util
import json
import math
import os
import signal
import subprocess
import threading
import time
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point32, PointStamped, Polygon, PoseStamped, Twist
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateThroughPoses, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray
from fwmid_trash.mission_control import MissionControl
from fwmid_trash.grasp_alignment import GraspAlignment
from fwmid_trash.manual_observe import ManualObserve
CATEGORY = {'bottle': 'recyclable', 'can': 'recyclable', 'cup': 'non_recyclable', 'paper': 'non_recyclable', 'battery': 'hazardous'}
CN = {'recyclable': '可回收', 'non_recyclable': '其他垃圾', 'hazardous': '有害垃圾'}
GRASP_RC = {0: 'grasped', 2: 'nothing', 3: 'lost', 4: 'aborted', 5: 'no_clearance', 6: 'place_blocked'}
RESULT_TEXT = {'grasped': '抓到并放好', 'nothing': '到观察位没找到（误识别/被拿走）', 'failed': '抓取报错', 'lost': '远看看到了、到位近看没认出（会再试一次）', 'aborted': '伸臂后中止（空抓/倒塌防护/重抓目标对不上），已回零', 'no_clearance': '放置要从身体左侧绕，左侧离障碍太近，没抓', 'place_blocked': '抓住了但放置前左侧太近，臂持物停在 P1', 'outside': '坐标在捡拾区外，跳过不清', 'other': '抓到的是旁边别的（底盘这边加的：原候选还在地上，放回队列）'}

def yaw_of(q):
    raise NotImplementedError('Core implementation is not included in this public release.')

class _Track:
    """跨帧追踪用的一条轨迹：同一个垃圾即使中间漏几帧，也继续累计（漏太多才丢）。

    10-20 用户："有时候检测不到，车就掠过去了"——车头相机 5 Hz、物体只有 20 像素，
    检测本身会闪。固定位置连续 3 次的判法，漏一次就白看；这里改成按轨迹累计：
    带速度预测的关联 + 允许连漏 6 帧，这样"看见-漏-看见-看见"也能凑够 3 次。
    """
    __slots__ = ('x', 'y', 'vx', 'vy', 'label', 'score', 'hits', 'misses', 't0', 't1', 'reported', 'ax', 'ay', 'aox', 'aoy')

    def __init__(self, x, y, label, score, t):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def predict(self, t):
        raise NotImplementedError('Core implementation is not included in this public release.')

class Picker(DogDetection, ManualObserve, GraspAlignment, MissionControl, Node):

    def __init__(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _load_zone_file(self):
        """网页画的操作区（~/ .ros/fwmid_trash/trash_zone.json）→ (zone, poly)；没有或不合格返回 (None, None)。
        10-31 文件里有 poly（多边形顶点）就用它，zone 取它的外接矩形"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    @staticmethod
    def _parse_poly(v):
        """[[x, y], ...] → [(x, y), ...]：≥ 3 点、都是有限数、面积 > 0.1 m²；不合格 None"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def zone_polygon(self):
        """当前多边形操作区；矩形区，或 zone 已被别处改掉（比如巡逻任务）、和多边形的外接矩形对不上 → None"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def on_zone(self, m):
        """网页 /api/zone 发来的操作区：校验后立刻生效（车在巡逻也改下一趟车道）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _on_arm_status(self, m):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _auto(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def on_js(self, m):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def on_det(self, m, sink):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def on_cmd(self, m):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _on_cmd_guarded(self, m):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def clear_saved_zone(self):
        """Remove the active region persistently; never fall back to launch defaults."""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def set(self, state, detail, event=True):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def publish_status(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wait(self, fut, timeout, keep=False):
        """等 future；巡逻被停（run_flag 落下）就不等了。keep=True：不看 run_flag（10-31 规划预览不在巡逻里，run_flag 本来就是 False）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def robot(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def to_frame(self, header, xyz, frame):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def pose(self, x, y, yaw):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def run_action(self, client, goal, timeout, until=None):
        """until：可选，每 0.1 s 问一次，返回 True 就取消动作、当成"到了"（返回 "near"）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def move_arm(self, waypoints, what):
        """waypoints: [(关节弧度, 用时秒)]，从当前角度出发"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def grid(self, m):
        """代价地图 → int16 二维数组，按消息缓存（10-27：原来每次 footprint_cost 都把上百万格重转一遍，
        cov_next_free 连查几十个点就卡几秒）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def stance_free(self, x, y, yaw, target):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def main(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _main(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def start_recording(self):
        """新一趟：建 ~/fw_runs/patrol_MMDD_HHMMSS/，起 rosbag（sqlite3）、开事件文件；wrist_det 从 /trash/status 的 run_dir 知道往哪存帧"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def stop_recording(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def finish_run(self):
        raise NotImplementedError('Core implementation is not included in this public release.')
    PLAN_DIR = os.path.expanduser('~/.ros/fwmid_trash/plans')
    PLAN_SEL = os.path.expanduser('~/.ros/fwmid_trash/plan_selected.json')

    def _odom_yaw(self):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def spin_measured(self, d, timeout):
        """spin_mode=measured 的原地转（见 __init__ 注释）。返回 (是否转起来过, 实测转了多少 rad)"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def spin_rel(self, d, timeout, checked=False):
        """原地转相对角 d（rad）。spin_mode=nav2：Nav2 Spin（+ spin_lead 提前停）；open：开环转角；measured：转起来后按实测角度停。返回是否转了"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def spin_cmd(self, d):
        """Spin 的目标差角：|d| 比提前停量（spin_lead_deg）大 2° 以上就少转 spin_lead（同 Gazebo bench_run.spin_by）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def robot_fresh(self, max_age=1.0):
        """同 robot()，但 TF 超过 max_age 秒没更新就当丢了（TF 缓存留 10 s，robot() 拿到的可能是旧位姿）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wait_localized(self, timeout=60.0):
        """10-27 实车：CPU 跑满时 odom→base_link 断过 2 分钟（map 帧都没了）。定位没了就原地等，不算"走不通"。返回 True = 恢复了"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def in_zone(self, x, y, tol=0.02):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def nearest_lane_index(self, lane, k):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def det_points(self, dets):
        """车头相机检测 → 地图点 [(xyz, 标签, 分数)]：巡逻区外 / 太高的丢掉"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def track_update(self, pts):
        """pts = [(地图系 xyz, 标签, 分数)]。更新轨迹，返回这批新确认（够了次数、还没上报过）的轨迹。

        关联：拿每条轨迹按速度预测的位置，跟这批检测比距离，最近的且 < track_gate 就算同一个；
        关联上就 hits+1、misses 清零、位置 EMA、速度平滑；没关联上 misses+1，漏太多就丢。
        确认条件：hits >= confirm（默认 3）且 t1-t0 >= track_min_span（默认 0.4 s）——
        后者防止三帧都是同一瞬间的抖动。
        """
        raise NotImplementedError('Core implementation is not included in this public release.')

    def to_body(self, xy, pose):
        """地图点 → 车身系 (x 前, y 左)"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def self_artifact(self, tr, c, rpose):
        """地图一致性（见 __init__）：是车身上的反光/影子就处理掉并返回 True"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def board_observe(self, dets):
        """车头相机这批检测 → 跨帧轨迹确认 → 记进候选板；返回板上有没有待清理的"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def stand_and_look(self, sec):
        """车停着、臂收好：车头相机看 sec 秒（不晃不糊），看到的记进候选板。返回新进队列的个数"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def clear_candidates(self):
        """照同事 patrol_cruise._clear_candidates：板上待清理的全部清完再回巡线。离车最近的先（按观察位）；不管结果都记到板上
        （没找到/报错/中止的位置之后不再建候选，抓到的不压制——同一处可能还有第二个）；抓到 / 近看没认出（那里确实有东西）
        才把旁边只看见过的顺带提进队列；每清完一个车停着看 candidate_look_s 秒。一次最多清 max_candidates_per_stop 个"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def recheck_seen(self):
        """照同事 patrol_cruise._recheck_seen（10-08 #4 可乐瓶只被认出一次没进队列）：一圈走完，只看见过、没进队列的
        逐个开到它的观察位（离目标 1.3 m、朝向目标）站着看 recheck_look_s 秒：又看见够数 → 照常清；还是没看见 → 记"没找到"压制"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def arm_xy(self, xy, pose):
        """地图点 → 臂底座系 (x, y)：臂根在 base_link 前 arm_mount_x、转 180°（同事整机 URDF T_base_arm）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def map_xy(self, axy, pose):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def known(self, xy):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def turn_toward(self, pt, thresh_deg=60.0):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def footprint_cost(self, x, y, yaw):
        """车身框（0.70×0.57）周边格的最高代价（0~100，未知 = 100）；超出地图 = 100"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def free_point(self, x, y, yaw=0.0):
        """车道点处车身框压到障碍/膨胀区（比如正好压在垃圾上）→ 0.6 m 内找车身框代价最低的点；找不到 → None"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _handle_target_once(self, tgt, here=False, cand=None):
        """处理一个垃圾，返回结果键（GRASP_RC 那一套 + other）。here = 臂就够得着，第 1 次不挪车"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_ready(self):
        """D435 的外参只在臂处于 cruise_hold/work0 时成立：臂在抓 / 在投就不用它的检测"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_points(self, dets):
        """wrist_det 的 base_link 点 → [(地图 xyz, 标签, 分数)]；巡逻区外的丢掉"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def in_window(self, xy, pose, lead=0.0):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def pick_ok(self, xy, pose):
        """停车后不补位、直接抓的判据：在小窗口里，或落在"直接抓"网格的可抓格子里（见 pick_map）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_watch(self):
        """巡逻途中每 0.1 s 调一次：D435 新确认的垃圾记为待抓；待抓的开进抓取窗口（或已经开不进去）→ 返回地图点，让巡逻停车"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_recheck(self, tgt, misses_required=3, timeout_s=10.0, phase='复查识别'):
        """Count distinct post-arrival inference results, including successful empty frames.

        Missing/failed requests produce no detection message and never count as a miss.
        The inactivity timeout only returns an inconclusive result; it cannot clear a target.
        """
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_look(self, tgt, sec, fresh_only=False):
        """停着让 D435 看 sec 秒，返回离 tgt 0.3 m 内检测的平均地图点（没看到 → None）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_adjust(self, tgt, pose):
        """只补一次：太近 → 先直线退到 grasp_x；侧偏 → 原地转对准；远近 → 直线进/退到 grasp_x。都走 Nav2 行为（自带碰撞检查）。
        10-29：原来先原地转再退——车身 0.73 m 长，原地转时车角扫过半径 ~0.45 m，两次把冲过头、在车头底下的电池扫走了
        （电池识别慢 2~3 s，车冲过 0.3~0.5 m）。现在离太近先直线退（直退不扫两边），退完重量位置再转"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def car_pick_adjust(self, tgt, pose):
        """Only the unreachable-target branch enters station movement.

        Keep the car's original observation/direct-pick path independent of base
        motion prerequisites. A successful adjustment supplies its fresh target.
        """
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wrist_pick(self, tgt):
        """D435 模式的一次抓取：停稳 → 近看一眼 → 在窗口里就抓；不在 → 只补一次 → 抓。抓不成就记失败、回巡线（不重试）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def relook_here(self):
        """底盘特有（狗的相机在臂上，没有这个问题）：车头相机看不到臂的工作区（车前 0.8 m 在画面下沿外），挨着的垃圾
        它分不开、清完也看不见。所以臂上 D435 近看时画面里**还有别的候选**（同事程序回 near_others ≥ 1），就原地再抓，
        不挪车；没有就不多花时间。抓到的就近候选记"抓到"。最多 relook_max 次"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def fresh_track(self, tgt, pose=None):
        """tgt 附近（track_gate 内）的跟踪点 skip_look_age 秒内刚命中过 → 返回它的地图点；
        给了 pose 还要求在抓取窗口里、离各边界 ≥ skip_look_margin。否则 None"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def pick_company(self, tgt, pose=None):
        """车已停在站位：调 arm_bridge 的 /trash/pick_here（同事的原地抓取：观察 → 识别 → 抓 → 按类别投放 → 收臂）。
        tgt=None：原地再抓（不带锁定位置，臂上相机看到什么抓什么；没看到就安静返回 False）。
        结果键放 self.last_result（按同事契约 GRASP_RC 映射 rc），回复原样放 self.last_out。
        抓到的不是锁定的那个（D435 算的位置离目标 > 0.30 m）→ last_result = "other"，原候选由 clear_candidates 放回队列"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def mark_grasped(self, gx, gy, skip_active=False):
        """D435 实际抓到 (gx, gy)：板上合并半径内最近的候选（看到/待清理/清理中）记"抓到"。
        skip_active：抓到的是旁边别的，正在清的那个不算（它还在地上）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def set_footprint(self, pad):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def place_held(self, rec, cat):
        """投放拿着的东西（/trash/arm_place）；车边走边投时把车身轮廓临时加宽，投完恢复"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def on_rm_js(self, m):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def home_settled_recent(self):
        """最近 0.5 s 的关节角（≥ 3 个、最新的 < 0.3 s 前）都在归位姿态内、且变化 < 0.5° → True"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def wait_arm_home(self, why):
        """等臂回到归位姿态并停稳 0.5 s（各关节变化 < 0.5°）。返回 True = 已归位 / 不用等；False = 超时或巡逻被停"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def arm_home_or_stop(self, why):
        """wait_arm_home；超时 → FAILED + 停止巡逻（车不带着没收回的臂开走）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def clear_local_costmap(self, why):
        """清局部代价地图（异步，不等结果）；clear_local_after_pick:=false 关"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def plan_len(self, x, y, yaw):
        """只算不走：规划到 (x, y, yaw) 的路线长度；规划不出 → None（走廊里横着停常规划不出）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def settle_pose(self, timeout=3.0, dpos=0.01, dyaw_deg=1.0, gap=0.4):
        """等车停稳、定位跟上：隔 gap 秒读两次位姿，位置差 < dpos、朝向差 < dyaw_deg 才算数（最多等 timeout）。
        10-19 真车：刚刹停 / 刚转完就读位姿，map→base_link 比实际晚 0.24 s（最多 0.94 s），算出的转角差几十度
        （收尾后车头偏 77°/39°/−52°，D435 看不到垃圾）。"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _bearing_err(self, tgt, pose):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def final_align(self, tgt, speed=0.08, max_travel=0.8):
        """10-17：站位收尾不用 Nav2——快到时 MPPI 给的速度/转速小于底盘死区，车不动 → 10 s 判没进展 → 后退恢复把车又挪远。
        改成 Spin 对准垃圾 + DriveOnHeading/BackUp 到抓取距离 grasp_x（两者都自带碰撞检查、最低速度 0.03 m/s 在死区外）。
        10-19：每次算转角前先 settle_pose（等停稳、定位跟上），转完再量、偏 > 4° 就补转（最多 3 次）；开完再量一次朝向"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def direct_approach(self, tgt):
        """10-19 快抓：垃圾就在车前方不远、原地转身和直线路线在代价地图上都畅通 → 原地转向对准 + 直线开到抓取距离，
        不走 Nav2 精确停车（Gazebo 第 1 批：Nav2 开到站位 15~65 s，最后对准磨蹭；"原地转 + 直线开"收尾 5 s）。
        返回 None = 不适用（交 Nav2），True/False = 直接开了、成没成。"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def reach_ok(self, tgt):
        """2026-10-21 用户："更加宽容、不做微调"——到位判据只有一条，不磨：
          离垃圾与 grasp_x 的差 |e| ≤ arrive_tol_m（默认 0.06）且车头偏 ≤ arrive_tol_deg（默认 8°）→ 直接抓；
          否则 → 放弃这坨（不慢速微调、不换站位，直接回去巡线）。
        窗口来源：真车实测每次停在 0.82~0.85 m（要 0.86）；臂系 x = −(离垃圾 − 0.175)，
          0.86±0.06 → −0.625~−0.745 仍在可达窗口 [−0.80, −0.62] 内。"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def approach(self, tgt, attempt):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _stand_rate(self, key):
        """这个方位/半径的到达率（拉普拉斯平滑：没跑过按 50%）"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def _stand_record(self, key, ok):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def observe(self, tgt):
        """臂在 work0，腕部相机识别：返回 (base_link 下位置, 长轴方向 or None, 标签)"""
        raise NotImplementedError('Core implementation is not included in this public release.')

    def grasp(self, c, ax, lab):
        raise NotImplementedError('Core implementation is not included in this public release.')

    def place(self, lab, tgt):
        raise NotImplementedError('Core implementation is not included in this public release.')

def main():
    raise NotImplementedError('Core implementation is not included in this public release.')
if __name__ == '__main__':
    import rclpy.executors
    main()
