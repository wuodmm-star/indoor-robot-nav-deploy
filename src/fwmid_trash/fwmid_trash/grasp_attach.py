#!/usr/bin/env python3
"""仿真夹爪（Gazebo 没有真夹爪物理）：/trash/gripper（std_msgs/String）"close" → 找离夹爪尖 ≤ attach_dist 的垃圾，
之后 30 Hz 把它摆在夹爪尖（真值：Gazebo 里 fwmid::rm_link6 的位姿 + 沿 z 0.21 m）；"open" → 松开（物体自由落下）。
发 /trash/gripper_state（String JSON：holding 物体名或空）。只有夹爪真的到了物体那里才夹得住。"""
import json
import math

import numpy as np
import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from rclpy.node import Node
from std_msgs.msg import String


def qmul(a, b):
    """四元数乘法，(x, y, z, w) 元组"""
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def qinv(a):
    return (-a[0], -a[1], -a[2], a[3])


def qmat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class GraspAttach(Node):
    def __init__(self):
        super().__init__("grasp_attach")
        self.attach_dist = float(self.declare_parameter("attach_dist", 0.06).value)
        self.get = self.create_client(GetEntityState, "/sim/get_entity_state")
        self.set = self.create_client(SetEntityState, "/sim/set_entity_state")
        self.items = []
        self.create_subscription(String, "/sim/trash_truth", lambda m: setattr(self, "items", json.loads(m.data)),
                                 rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/trash/gripper", self.on_cmd, 10)
        self.state_pub = self.create_publisher(String, "/trash/gripper_state", 10)
        self.holding = ""
        self.q_link = None; self.q_rel = None; self.cand_q = {}
        self.tip = None
        self.busy = False
        self.create_timer(1 / 30.0, self.tick)

    def call(self, cli, req, cb):
        if cli.service_is_ready():
            cli.call_async(req).add_done_callback(lambda f: cb(f.result()))

    def on_cmd(self, m):
        if m.data == "open":
            if self.holding:
                self.get_logger().info("松开 %s" % self.holding)
            self.holding = ""
        elif m.data == "close" and not self.holding and self.tip is not None:
            best, bd = "", 9.0
            pending = [it["name"] for it in self.items]
            self._pick(pending, best, bd)

    def _pick(self, names, best, bd):
        if not names:
            if best and bd <= self.attach_dist:
                self.holding = best
                # 10-17：记下物体相对夹爪的朝向，之后保持（原来直接把物体朝向设成夹爪连杆朝向 → 立着的罐子被拧歪，松开斜着掉、碰箱壁弹出）
                self.q_rel = qmul(qinv(self.q_link), self.cand_q.get(best, self.q_link)) if self.q_link else None
                self.get_logger().info("夹住 %s（离夹爪尖 %.1f cm）" % (best, bd * 100))
            else:
                self.get_logger().warning("夹空了：最近的垃圾离夹爪尖 %.1f cm" % (bd * 100))
            return
        r = GetEntityState.Request(); r.name, r.reference_frame = names[0], "world"

        def cb(res):
            nb, nd = best, bd
            if res is not None and res.success:
                p = res.state.pose.position; o = res.state.pose.orientation
                self.cand_q[names[0]] = (o.x, o.y, o.z, o.w)
                d = math.dist((p.x, p.y, p.z), self.tip[0])
                if d < bd:
                    nb, nd = names[0], d
            self._pick(names[1:], nb, nd)
        self.get.call_async(r).add_done_callback(lambda f: cb(f.result()))

    def tick(self):
        if self.busy or not self.get.service_is_ready():
            return
        self.busy = True
        r = GetEntityState.Request(); r.name, r.reference_frame = "fwmid::rm_link6", "world"

        def cb(f):
            self.busy = False
            res = f.result()
            if res is None or not res.success:
                return
            p, q = res.state.pose.position, res.state.pose.orientation
            R = qmat(q); tip = np.array([p.x, p.y, p.z]) + R[:, 2] * 0.21
            self.tip = (tuple(tip), R); self.q_link = (q.x, q.y, q.z, q.w)
            if self.holding:
                s = EntityState(); s.name, s.reference_frame = self.holding, "world"
                c = tip + R[:, 2] * 0.0
                s.pose.position.x, s.pose.position.y, s.pose.position.z = map(float, c)
                if self.q_rel is not None:
                    qo = qmul(self.q_link, self.q_rel)
                    s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z, s.pose.orientation.w = map(float, qo)
                else:
                    s.pose.orientation = q
                rq = SetEntityState.Request(); rq.state = s
                self.set.call_async(rq)
            self.state_pub.publish(String(data=json.dumps({"holding": self.holding})))
        self.get.call_async(r).add_done_callback(cb)


def main():
    rclpy.init(); n = GraspAttach()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    import rclpy.executors
    main()
