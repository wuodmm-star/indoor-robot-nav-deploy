#!/usr/bin/env python3
"""定位链 TF 断开监测（2026-10-27，验收任务书前置条件："巡逻负载下 30 分钟内 TF 没有断开超过 0.5 s"）。

每 50 ms 查一次 map→base_link、odom→base_link、map→odom 的最新时间戳，算"多久没更新"（age）：
  age > gap_s（默认 0.5 s）记一次断开，记下起止时刻和最长 age；查不到（帧不存在）也算断开。
每 60 s 往 out_dir/tf_gaps.jsonl 写一行汇总，结束（duration_s 到或 Ctrl-C）写 tf_summary.json：
  {样本数, 各段 age 的 p50/p90/p99/最大, 断开次数, 最长断开, 判定}
只读 TF，不发任何东西。"""
import json
import os
import signal
import time

import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

PAIRS = (("map", "base_link"), ("odom", "base_link"), ("map", "odom"))


class TfGapMonitor(Node):
    def __init__(self):
        super().__init__("tf_gap_monitor")
        p = lambda k, d: self.declare_parameter(k, d).value
        self.gap_s = float(p("gap_s", 0.5))
        self.duration = float(p("duration_s", 1800.0))
        self.out_dir = os.path.expanduser(str(p("out_dir", "~/fw_runs/tf_soak_%s" % time.strftime("%m%d_%H%M%S"))))
        os.makedirs(self.out_dir, exist_ok=True)
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.ages = {pr: [] for pr in PAIRS}
        self.gaps = {pr: [] for pr in PAIRS}                  # [(开始墙钟, 持续 s)]
        self.gap_open = {pr: None for pr in PAIRS}
        self.n = 0
        self.t0 = time.time(); self.last_flush = self.t0

    def age(self, a, b):
        try:
            t = self.tf.lookup_transform(a, b, rclpy.time.Time())
        except Exception:  # noqa: BLE001  帧不存在 / 树断开
            return None
        return (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds * 1e-9

    def sample(self):
        now = time.time(); self.n += 1
        for pr in PAIRS:
            a = self.age(*pr)
            if a is not None:
                self.ages[pr].append(a)
            bad = a is None or a > self.gap_s
            if bad and self.gap_open[pr] is None:
                self.gap_open[pr] = now
            elif not bad and self.gap_open[pr] is not None:
                self.gaps[pr].append((self.gap_open[pr], now - self.gap_open[pr])); self.gap_open[pr] = None

    def stats(self, final=False):
        out = dict(t=time.strftime("%H:%M:%S"), elapsed_s=round(time.time() - self.t0, 1), samples=self.n, gap_threshold_s=self.gap_s)
        for pr in PAIRS:
            k = "%s->%s" % pr
            g = list(self.gaps[pr])
            if final and self.gap_open[pr] is not None:
                g.append((self.gap_open[pr], time.time() - self.gap_open[pr]))
            A = np.array(self.ages[pr]) if self.ages[pr] else np.array([np.nan])
            out[k] = dict(age_p50=round(float(np.nanpercentile(A, 50)), 3), age_p90=round(float(np.nanpercentile(A, 90)), 3),
                          age_p99=round(float(np.nanpercentile(A, 99)), 3), age_max=round(float(np.nanmax(A)), 3),
                          missing=self.n - len(self.ages[pr]), gaps=len(g), longest_gap_s=round(max([d for _, d in g], default=0.0), 2),
                          gap_starts=[time.strftime("%H:%M:%S", time.localtime(s)) for s, _ in g[-10:]])
        mb = out["map->base_link"]
        out["pass"] = mb["gaps"] == 0 and mb["missing"] == 0
        return out

    def run(self):
        stop = {"v": False}
        signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("v", True))
        signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("v", True))
        t_start = time.time() + 3.0                            # 先让 TF 缓存填起来
        while rclpy.ok() and not stop["v"] and time.time() - self.t0 < self.duration + 3.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() < t_start:
                continue
            self.sample()
            if time.time() - self.last_flush > 60.0:
                self.last_flush = time.time()
                with open(os.path.join(self.out_dir, "tf_gaps.jsonl"), "a") as f:
                    f.write(json.dumps(self.stats(), ensure_ascii=False) + "\n")
        s = self.stats(final=True)
        with open(os.path.join(self.out_dir, "tf_summary.json"), "w") as f:
            json.dump(s, f, ensure_ascii=False, indent=1)
        print(json.dumps(s, ensure_ascii=False))


def main():
    rclpy.init()
    n = TfGapMonitor()
    n.run()
    n.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    main()
