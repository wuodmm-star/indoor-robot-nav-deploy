#!/usr/bin/env python3
"""底层话题发布频率监控（只读）：原始字节订阅不解包；BEST_EFFORT 兼容所有发布者。
用法：rate_mon.py snap 15         → 测 15 秒打印表格
      rate_mon.py log <csv>        → 一直跑，每秒写一行各话题条数（给巡逻时回看），Ctrl-C/TERM 结束
"""
import sys, time, csv, signal, statistics
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message
TOPICS = ["/cmd_vel", "/ctrl_cmd", "/steering_ctrl_cmd", "/io_cmd", "/motor_cmd",
          "/ctrl_fb", "/steering_ctrl_fb", "/lf_wheel_fb", "/lr_wheel_fb", "/rf_wheel_fb", "/rr_wheel_fb",
          "/front_angle_fb", "/rear_angle_fb", "/motor_fb", "/io_fb", "/bms_fb", "/error_fb",
          "/odom", "/high_frequency_odometry", "/Odometry", "/rslidar_points_init", "/rslidar_imu_init", "/scan", "/tf"]
class Mon(Node):
    def __init__(self):
        super().__init__("rate_monitor_ro")
        types, last_n, stable_since, t0 = {}, -1, time.monotonic(), time.monotonic()
        while time.monotonic() - t0 < 15.0:                 # 等话题发现稳定：连续 2 s 没有新话题
            rclpy.spin_once(self, timeout_sec=0.2); types = dict(self.get_topic_names_and_types())
            if len(types) != last_n: last_n, stable_since = len(types), time.monotonic()
            elif time.monotonic() - stable_since > 2.0 and len(types) > 5: break
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=50)
        self.t = {}; self.n1 = {}
        for tp in TOPICS:
            if tp not in types: continue
            self.t[tp] = []
            self.create_subscription(get_message(types[tp][0]), tp, lambda m, tp=tp: self.cb(tp), qos, raw=True)
        self.missing = [tp for tp in TOPICS if tp not in types]
    def cb(self, tp):
        self.t[tp].append(time.monotonic())
def snap(sec):
    rclpy.init(); n = Mon(); t0 = time.monotonic()
    while time.monotonic() - t0 < sec: rclpy.spin_once(n, timeout_sec=0.05)
    dur = time.monotonic() - t0
    print("%-26s %8s %9s %9s %9s" % ("话题", "频率Hz", "最大间隔ms", "间隔抖动ms", "条数"))
    for tp in TOPICS:
        if tp not in n.t: continue
        ts = n.t[tp]
        if len(ts) < 2: print("%-26s %8s %9s %9s %9d" % (tp, "0" if not ts else "~", "-", "-", len(ts))); continue
        gaps = [(b - a) * 1000 for a, b in zip(ts, ts[1:])]
        print("%-26s %8.1f %9.0f %9.1f %9d" % (tp, (len(ts) - 1) / (ts[-1] - ts[0]), max(gaps), statistics.pstdev(gaps), len(ts)))
    if n.missing: print("现在没有这些话题：", " ".join(n.missing))
    n.destroy_node(); rclpy.shutdown()
LOG_TOPICS = ["/cmd_vel", "/ctrl_cmd", "/steering_ctrl_cmd", "/ctrl_fb", "/odom", "/Odometry", "/scan"]
# 常驻只记底盘链（速度指令 → 底盘指令 → 底盘反馈 → 轮速里程计）+ 激光里程计 / 扫描；其余（同驱动同频的轮子 / 转角反馈、TF、200 Hz IMU、点云）只在 snap 里测
def log(path):
    """每秒一行：每个话题 条数 + 这一秒里最大间隔 ms（一条没来就记离上一条多久）"""
    global TOPICS
    TOPICS = LOG_TOPICS
    rclpy.init(); n = Mon()
    cols = [c for c in LOG_TOPICS if c in n.t]
    f = open(path, "w", newline=""); w = csv.writer(f)
    w.writerow(["time"] + [h for c in cols for h in (c + " n", c + " maxgap_ms")]); f.flush()
    last = {c: None for c in cols}
    def tick():
        now = time.monotonic(); row = [time.strftime("%H:%M:%S")]
        for c in cols:
            ts = n.t[c]; n.t[c] = []; mx = 0.0
            for t in ts:
                if last[c] is not None: mx = max(mx, (t - last[c]) * 1000)
                last[c] = t
            gap = mx if ts else ((now - last[c]) * 1000 if last[c] else -1)
            row += [len(ts), round(gap)]
        w.writerow(row); f.flush()
    n.create_timer(1.0, tick)
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    f.close(); n.destroy_node(); rclpy.try_shutdown()
if __name__ == "__main__":
    (snap(float(sys.argv[2])) if sys.argv[1] == "snap" else log(sys.argv[2]))
