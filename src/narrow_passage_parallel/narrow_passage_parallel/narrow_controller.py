"""窄门跟随控制器（输出隔离在 /cmd_vel_narrow）—— 含【居中通过】。

版本历史
--------
v1（原版）: ω 取"路径在该点的切线方向 × 0.5"—— 前馈而非反馈。路径点间距只有
           1.5cm，门入口那段墙还没合拢、中心线本身不确定，切线角抖动 ±26°，
           ω 被反复打到 0.2 rad/s 上限（实车实测 0.006~0.2 之间跳）。
v2: 改成纯追踪 + 航向误差反馈，ω 稳定。但横向偏差只在 >0.12m 才处理，
    中间段没有主动回中，是"斜着蹭过去"。
v3（本版）: 加入【居中通过】——
    * 前视点按 |x| >= lookahead_x 取"第一个够远的点"（而不是"离 lookahead_x 最近的
      点"）—— 旧写法在路径起点比 lookahead_x 还近时永远只瞄起点，等于没有前视；
    * 居中优先：横向偏差 |lateral| > center_deadband 时换用更大的航向增益，
      且速度按 (1 - |lateral| / lateral_hold) 线性下降 —— 越偏越先修方向；
    * |lateral| >= lateral_hold 时 vx=0，原地转正后再走；
    * 偏中后正常前视前进，靠朝向门中心自然把车压在中线上。

现场预期：车在门前横向误差 ~1cm 时，vx=0.18、ω≈0（本来就居中）；
若偏心 10cm，则 vx 降到 ~0.06、ω 约 0.15 rad/s 往回掰。
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String


def clamp(v, lim):
    return max(-lim, min(lim, v))


class NarrowPassageController(Node):
    def __init__(self):
        super().__init__('narrow_passage_controller')
        self.declare_parameter('path_topic', '/narrow_passage/reference_path')
        self.declare_parameter('status_topic', '/narrow_passage/status')
        self.declare_parameter('staging_topic', '/narrow_passage/staging_reached')
        self.declare_parameter('cmd_topic', '/cmd_vel_narrow')
        # ---- 全向居中（2026-10-14 实车实测后【关闭】）----
        # 原意：到达待行位后用横移把车对到门中线，而不是靠转向掰。
        # 实测结论（2026-10-14，A/B 对照，编码器脉冲为准）：
        #     A 前进 (x=0.05) → gear 6,x 发出 → 编码器 +544  → 底盘执行 ✅
        #     B 横移 (y=0.05) → gear 8,y 发出 → 编码器 +0     → 底盘不执行 ❌
        #   即：这台底盘用标准 CtrlCmd + crab 档(8) 做不出横移。
        #   厂商 SDK 里另有 Front/RearVelocityFreeCtrlCmd、Front/RearAngleFreeCtrlCmd
        #   等专用消息，全向能力很可能在那条路上；仓库里没有档位表可查。
        # 另注：ctrl_fb_gear 恒为 0、ctrl_fb_*_linear 在车真动时也读 0 —— 反馈这些
        #   字段不可信，只有轮速编码器脉冲是可靠的。
        # 所以这里默认关闭：居中回退到【转向】方案（偏心增益加倍 + 线性降速 +
        #   偏太多先原地转正）。全向通路保留在代码里，将来打通了再打开。
        self.declare_parameter('center_with_lateral', False)
        self.declare_parameter('center_lateral_gain', 0.80)
        self.declare_parameter('max_vy', 0.10)
        # ---- 前视 ----
        self.declare_parameter('lookahead_x', 0.50)     # 前视距离（沿路径 x 取第一个 >= 此值的点）
        # ---- 居中 ----
        self.declare_parameter('center_deadband', 0.03)  # 横向偏差小于此值算"已居中"
        self.declare_parameter('lateral_hold', 0.15)     # 横向偏差超过此值：先原地转正，不前进
        self.declare_parameter('heading_gain', 0.80)     # 已居中时的航向增益
        self.declare_parameter('center_gain', 1.60)      # 偏心时的航向增益（居中优先）
        # ---- 速度限幅 ----
        self.declare_parameter('max_vx', 0.18)
        self.declare_parameter('min_vx', 0.04)
        self.declare_parameter('max_w', 0.25)
        self.declare_parameter('slowdown_yaw', 0.30)     # 航向误差超过此值按比例减速
        self.declare_parameter('lateral_gain', 0.45)     # 横移项（4T4D 底盘会丢弃）
        # ---- 倒车（2026-10-14 加）----
        # 用倒车换取转向空间：门已很近而车又偏得多时，原地转正会顶在门上；
        # 边慢慢倒退边转，既拉开距离又给转向留出弧长。倒车速度限制得很小。
        self.declare_parameter('allow_reverse', True)
        self.declare_parameter('max_vx_reverse', 0.10)   # 倒车最大速度 m/s
        self.declare_parameter('reverse_near_x', 0.60)   # 前视点比这还近就允许倒车换空间
        self.declare_parameter('path_timeout_s', 0.50)
        # 【2026-10-14】底盘实测不执行"纯旋转"(vx=0)：前进能执行(+544 脉冲)、
        # 原地转 (vx=0, w=-0.2) 编码器一动不动、横移也不执行。
        # 所以任何"要转向"的场合都带上一点前进速度 —— 真车也是这么开的，
        # 不会原地拧方向盘。creep_vx 就是这个最小前进分量。
        self.declare_parameter('creep_vx', 0.05)
        self.path = None
        self.status = 'WAITING'
        self.staging = False
        self.path_stamp = 0.0
        self.publisher = self.create_publisher(
            Twist, self.get_parameter('cmd_topic').value, 10)
        self.create_subscription(Path, self.get_parameter('path_topic').value,
                                 self.on_path, 10)
        self.create_subscription(String, self.get_parameter('status_topic').value,
                                 self.on_status, 10)
        self.create_subscription(Bool, self.get_parameter('staging_topic').value,
                                 lambda m: setattr(self, 'staging', m.data), 10)
        self.timer = self.create_timer(0.05, self.control_tick)
        self.get_logger().info(
            'Candidate controller v3 (centering) started; output isolated on %s'
            % self.get_parameter('cmd_topic').value)

    def on_path(self, msg):
        self.path = msg if len(msg.poses) >= 2 else None
        self.path_stamp = self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, msg):
        self.status = msg.data

    def control_tick(self):
        cmd = Twist()
        g = self.get_parameter
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = (self.path is not None
                 and now - self.path_stamp
                 < float(g('path_timeout_s').value))
        if fresh and self.status == 'PASSABLE':
            pts = sorted(((float(p.pose.position.x), float(p.pose.position.y))
                          for p in self.path.poses), key=lambda q: q[0])
            # 前视点：取"第一个够远的点"。旧写法取"离 lookahead_x 最近的"，
            # 当路径起点比 lookahead_x 还近时永远只瞄起点，等于没有前视。
            lx = float(g('lookahead_x').value)
            target = None
            for q in pts:
                if q[0] >= lx:
                    target = q
                    break
            if target is None:
                target = pts[-1]
            px, py = target
            lateral = py
            dead = float(g('center_deadband').value)
            hold = float(g('lateral_hold').value)

            if px <= 1e-3:
                # 前视点几乎在正侧方/身后（多半是冲过头了）：只转；允许倒车时边退边转
                if bool(g('allow_reverse').value):
                    cmd.linear.x = -float(g('max_vx_reverse').value)
                else:
                    cmd.linear.x = 0.0
                cmd.angular.z = clamp(
                    float(g('center_gain').value) * math.atan2(py, 0.05),
                    float(g('max_w').value))
            elif (self.staging and bool(g('center_with_lateral').value)
                  and abs(lateral) > dead):
                # 【全向居中】已到待行位且偏心 → 只发横移（需底盘支持 crab 档；本底盘实测不支持）
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                cmd.linear.y = clamp(
                    float(g('center_lateral_gain').value) * lateral,
                    float(g('max_vy').value))
            else:
                heading_err = math.atan2(py, px)
                off_center = abs(lateral) > dead
                gain = (float(g('center_gain').value) if off_center
                        else float(g('heading_gain').value))
                cmd.angular.z = clamp(gain * heading_err,
                                      float(g('max_w').value))
                if abs(lateral) >= hold:
                    if (bool(g('allow_reverse').value)
                            and px < float(g('reverse_near_x').value)):
                        cmd.linear.x = -float(g('max_vx_reverse').value)
                    else:
                        # 原来是 0.0（原地转正），但底盘不执行纯旋转 →
                        # 改成"边慢速前进边转"，让底盘肯动
                        cmd.linear.x = float(g('creep_vx').value)
                else:
                    slow = 1.0
                    if off_center:
                        # 居中优先：横向偏差越大越慢
                        slow = max(0.15, 1.0 - abs(lateral) / hold)
                    sy = float(g('slowdown_yaw').value)
                    if abs(heading_err) > sy:
                        slow = min(slow, max(0.25, sy / abs(heading_err)))
                    base = min(float(g('max_vx').value),
                               max(float(g('min_vx').value), 0.45 * px))
                    # 同样保证一个最小前进分量，避免"指令小到等于零 → 底盘不动"
                    vx = max(float(g('creep_vx').value), base * slow)
                    cmd.linear.x = clamp(vx, float(g('max_vx').value))
                cmd.linear.y = clamp(
                    float(g('lateral_gain').value) * lateral, 0.06)
        self.publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = NarrowPassageController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
