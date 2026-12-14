"""Manual return to the higher patrol observation pose via arm_prepare; never starts patrol/grasp."""
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty


class ManualObserve:
    def init_manual_observe(self, p, cb):
        # Same high pose as company arm_zero, work0, cruise_hold and the home monitor.
        self.observe_target_deg = np.array(p("manual_observe_joints_deg",
            [0.019, 75.273, -140.593, 0.006, -79.966, 0.001]), dtype=float)
        self.observe_cancel = threading.Event()
        self.observe_status = dict(busy=False, seq=0, outcome="", detail="")
        self.observe_actions = {}
        self.observe_last_drive = 0.0
        self.arm_status_received = 0.0
        self.arm_status_data = {}
        self.observe_stop_pub = self.create_publisher(Empty, "/trash/arm_stop", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for action in ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin",
                       "backup", "drive_on_heading", "axis_drive", "lateral_shift"):
            self.create_subscription(GoalStatusArray, "/" + action + "/_action/status",
                lambda m, a=action: self.observe_actions.__setitem__(a, any(s.status in (1, 2, 3) for s in m.status_list)),
                qos, callback_group=cb)
        self.create_subscription(Twist, "/cmd_vel", self.observe_on_velocity, 10, callback_group=cb)

    def observe_on_velocity(self, m):
        if max(abs(m.linear.x), abs(m.linear.y), abs(m.angular.z)) > .001:
            self.observe_last_drive = time.monotonic()

    def observe_base_pose(self):
        t = self.tf.lookup_transform("odom", "base_link", rclpy.time.Time())
        age = self.get_clock().now().nanoseconds / 1e9 - t.header.stamp.sec - t.header.stamp.nanosec / 1e9
        if not -.2 <= age <= 1.0:
            raise RuntimeError("底盘位置反馈过期，请稍后重试")
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def observe_guard(self, initial=False):
        if self.run_flag or any(self.observe_actions.values()):
            raise RuntimeError("请先停止巡逻和导航，再回到观测位置")
        if time.monotonic() - self.observe_last_drive < 1.0:
            raise RuntimeError("底盘尚未停稳，请松开移动控制后重试")
        if time.time() - self.arm_status_received > 3.0 or not self.arm_status_data.get("enabled"):
            raise RuntimeError("机械臂未就绪或状态过期")
        if self.rm_q is None or time.time() - self.rm_q[0] > 1.0:
            raise RuntimeError("收不到新的机械臂关节反馈")
        if not np.isfinite(self.rm_q[1]).all():
            raise RuntimeError("机械臂关节反馈无效")
        if initial:
            if self.arm_busy or (self.place_thread is not None and self.place_thread.is_alive()):
                raise RuntimeError("机械臂正在执行抓放，请等动作结束")
            if self.holding or (self.arm_status_data.get("last") or {}).get("holding"):
                raise RuntimeError("夹爪仍报告持物，请先处理当前抓放任务")

    def request_observe(self):
        # Called under Picker.lock: a second click or start cannot create another worker.
        if self.worker is not None and self.worker.is_alive():
            self.set(self.st["state"], "回观测位未执行：上一任务仍在执行或收尾")
            return
        try:
            if self.grasp_mode != "company":
                raise RuntimeError("此按钮仅用于本车机械臂")
            self.observe_guard(initial=True)
        except Exception as exc:
            self.set(self.st["state"], "回观测位未执行：" + str(exc))
            return
        self.observe_cancel.clear()
        self.observe_status = dict(busy=True, seq=self.observe_status["seq"] + 1,
                                   outcome="running", detail="正在确认底盘停稳")
        self.set("OBSERVE", "正在回到观测位置：确认停稳后调用本车归位动作")
        self.worker = threading.Thread(target=self.return_to_observe, daemon=True)
        self.worker.start()

    def observe_at_target(self):
        h = [(t, q) for t, q in list(self.rm_hist) if time.time() - t <= .7]
        if len(h) < 3 or time.time() - h[-1][0] > .3 or h[-1][0] - h[0][0] < .45:
            return False
        q = np.array([q for _, q in h])
        return bool(np.isfinite(q).all() and np.max(np.abs(q - self.observe_target_deg)) < self.home_tol
                    and np.max(np.ptp(q, axis=0)) < .5)

    def return_to_observe(self):
        fut = None
        outcome, detail = "failed", "回到观测位置失败"
        try:
            origin = self.observe_base_pose()
            def check():
                if self.observe_cancel.is_set() or getattr(self, "shutting_down", False):
                    raise RuntimeError("回观测位已停止")
                self.observe_guard()
                p = self.observe_base_pose()
                dy = math.atan2(math.sin(p[2]-origin[2]), math.cos(p[2]-origin[2]))
                if math.hypot(p[0]-origin[0], p[1]-origin[1]) > .015 or abs(dy) > math.radians(1):
                    raise RuntimeError("检测到底盘移动，已中止回观测位")
            until = time.monotonic() + 1.0
            while time.monotonic() < until:
                check(); time.sleep(.05)
            if not self.prep_cli.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("机械臂归位服务未启动")
            with self.lock:
                check(); self.observe_guard(initial=True)
                fut = self.prep_cli.call_async(self.Trigger.Request())
            # A stopped arm process may need up to 150 s to initialize, then 30 s to prepare.
            deadline = time.monotonic() + 190.0
            while not fut.done():
                check(); self.cmd_pub.publish(Twist())
                if time.monotonic() >= deadline:
                    raise RuntimeError("机械臂归位服务超时")
                time.sleep(.05)
            check()
            r = fut.result()
            if r is None or not r.success:
                raise RuntimeError("机械臂归位失败：" + (r.message[:240] if r else "无回复"))
            until = time.monotonic() + 5.0
            while not self.observe_at_target():
                check(); self.cmd_pub.publish(Twist())
                if time.monotonic() >= until:
                    raise RuntimeError("服务已返回，但关节反馈未确认到达观测位")
                time.sleep(.05)
            check()
            outcome, detail = "succeeded", "已回到高位观测位置，关节反馈确认到位并停稳"
        except Exception as exc:
            detail = str(exc)
            outcome = "stopped" if self.observe_cancel.is_set() else "failed"
            if fut is not None:
                # Trigger has no cancellation protocol. Keep ownership while stopping the
                # real arm process, including a process still in startup, until it replies.
                until = time.monotonic() + 190.0
                while True:
                    self.observe_stop_pub.publish(Empty()); self.cmd_pub.publish(Twist())
                    if fut.done() or time.monotonic() >= until:
                        break
                    time.sleep(.5)
        finally:
            with self.lock:
                if self.observe_cancel.is_set():
                    outcome, detail = "stopped", "回观测位已停止"
                self.observe_status.update(busy=False, outcome=outcome, detail=detail)
                self.set("STOPPED" if outcome != "failed" else "FAILED", detail)
