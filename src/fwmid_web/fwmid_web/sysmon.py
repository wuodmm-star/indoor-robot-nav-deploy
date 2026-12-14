"""网页"系统负载"卡片的数据源（2026-10-27，用户："在网页上实时检测负载"）。

起因：同一天车上两次定位断开、一次 SSH 都连不上，事后才知道是"某个进程把 CPU 吃满"（感知服务 862%、
压测残留进程一直调 DINO）。这个模块每秒采样一次，网页 GET /api/sys 直接看：
  每核占用/频率、负载、内存、GPU、温度、输入电压/电流、CPU 前 10 的进程（带中文名）、定位 TF 延迟、最近 2 分钟曲线。
全部只读 /proc 和 /sys，不调 tegrastats（要 root 且会被别处 --stop 停掉）。单次采样 ~5 ms。"""
import glob
import os
import threading
import time
from collections import deque

# 进程命令行关键字 → 网页上显示的中文名（按顺序匹配，先到先得）
PROC_NAMES = [
    ("observed_perception", "感知服务 DINO+SAM3"), ("perception_server", "感知服务 DINO+SAM3"),
    ("groundingdino_worker", "DINO 推理进程"), ("sam3_worker", "SAM3 推理进程"),
    ("fastlio", "激光里程计 fast-lio"), ("hdl_container", "hdl 定位"), ("cloud_filter", "点云过滤"),
    ("rslidar_sdk", "雷达驱动"), ("pointcloud_to_laserscan", "点云转激光"),
    ("controller_server", "Nav2 控制器"), ("planner_server", "Nav2 规划器"), ("bt_navigator", "Nav2 行为树"),
    ("behavior_server", "Nav2 行为"), ("map_server", "地图服务"), ("velocity_smoother", "速度平滑"),
    ("door_prealign", "窄门预判"), ("yhs_can", "底盘 CAN"), ("rosbridge", "网页桥 rosbridge"),
    ("web_server", "网页服务"), ("wrist_detector", "D435 识别"), ("picker", "捡垃圾总控"),
    ("arm_bridge", "机械臂桥"), ("patrol_grasp", "抓取进程"), ("opennav_coverage", "覆盖规划"),
    ("rviz2", "rviz"), ("gnome-shell", "桌面 gnome"), ("Xorg", "桌面 X"), ("code-server", "VS Code"),
    ("node ", "VS Code / node"), ("fw_health_logger", "供电记录"), ("ros2 bag", "录包"),
]


def _rd(path, default=""):
    try:
        with open(path) as f:
            return f.read().strip()
    except (OSError, TypeError, ValueError):
        return default


def _cpu_times():
    """/proc/stat 每核 (busy, total)"""
    out = []
    for ln in _rd("/proc/stat").splitlines():
        if ln.startswith("cpu") and ln[3:4].isdigit():
            v = [int(x) for x in ln.split()[1:]]
            idle = v[3] + (v[4] if len(v) > 4 else 0)
            out.append((sum(v) - idle, sum(v)))
    return out


def _proc_label(cmd):
    for key, name in PROC_NAMES:
        if key in cmd:
            return name
    exe = cmd.split(" ")[0].rsplit("/", 1)[-1]
    return exe[:24] or "?"


class SysMon:
    def __init__(self, tf_age_fn=None, period=1.0, history_s=120):
        self.tf_age_fn = tf_age_fn                              # 返回 map→base_link 多少秒没更新（None = 查不到）
        self.period = period
        self.hist = deque(maxlen=int(history_s / period))
        self.latest = {}
        self.lock = threading.Lock()
        self.hz = os.sysconf("SC_CLK_TCK")
        self.ncpu = os.cpu_count() or 1
        self.gpu_load = next(iter(glob.glob("/sys/devices/platform/bus@0/17000000.gpu/load")
                                  + glob.glob("/sys/devices/platform/*gpu*/load") + glob.glob("/sys/devices/*/*/*gpu*/load")), None)
        self.zones = {_rd(z + "/type"): z + "/temp" for z in glob.glob("/sys/devices/virtual/thermal/thermal_zone*")}
        self.rails = {}
        for d in glob.glob("/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*"):
            for lab in glob.glob(d + "/in*_label"):
                n = lab.rsplit("/in", 1)[1].split("_")[0]
                name = _rd(lab)
                if not name.startswith("sum"):
                    self.rails[name] = ("%s/in%s_input" % (d, n), "%s/curr%s_input" % (d, n))
        self.freq_files = sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"))
        self._prev_cpu, self._prev_proc, self._prev_t = _cpu_times(), self._proc_ticks(), time.time()
        self.last_req = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    def _proc_ticks(self):
        out = {}
        for p in os.listdir("/proc"):
            if not p.isdigit():
                continue
            st = _rd("/proc/%s/stat" % p)
            if not st:
                continue
            try:
                rest = st[st.rindex(")") + 2:].split()
                out[int(p)] = int(rest[11]) + int(rest[12])      # utime + stime
            except (ValueError, IndexError):
                continue
        return out

    def _loop(self):
        while True:
            time.sleep(self.period)
            if time.time() - self.last_req > 5.0:              # 10-27 降负载：5 s 内没人看网页负载卡片就不采
                continue
            try:
                self._sample()
            except Exception:  # noqa: BLE001  采样失败不影响网页服务
                pass

    def _sample(self):
        now = time.time(); dt = max(1e-3, now - self._prev_t)
        cur = _cpu_times()
        cores = [round(100.0 * (b1 - b0) / max(1, t1 - t0), 1) for (b0, t0), (b1, t1) in zip(self._prev_cpu, cur)]
        procs = self._proc_ticks()
        top = sorted(((pid, (tk - self._prev_proc.get(pid, tk)) / self.hz / dt * 100.0) for pid, tk in procs.items()),
                     key=lambda x: -x[1])[:10]
        top_out = []
        for pid, pct in top:
            if pct < 1.0:
                continue
            cmd = _rd("/proc/%d/cmdline" % pid).replace("\0", " ")
            nice = _rd("/proc/%d/stat" % pid)
            try:
                nice = int(nice[nice.rindex(")") + 2:].split()[16])
            except (ValueError, IndexError):
                nice = 0
            top_out.append(dict(pid=pid, cpu=round(pct, 1), name=_proc_label(cmd), nice=nice, cmd=cmd[:140]))
        self._prev_cpu, self._prev_proc, self._prev_t = cur, procs, now
        mem = {}
        for ln in _rd("/proc/meminfo").splitlines():
            k, _, v = ln.partition(":")
            if k in ("MemTotal", "MemAvailable"):
                mem[k] = int(v.split()[0]) // 1024
        freqs = [int(_rd(f, "0") or 0) // 1000 for f in self.freq_files]
        temps = {k: round(int(_rd(v, "0") or 0) / 1000.0, 1) for k, v in self.zones.items() if _rd(v)}
        rails = {}
        for name, (vf, cf) in self.rails.items():
            v, c = _rd(vf), _rd(cf)
            if v and c:
                rails[name] = dict(mV=int(v), mA=int(c), W=round(int(v) * int(c) / 1e6, 2))
        gpu = round(int(_rd(self.gpu_load, "0") or 0) / 10.0, 1) if self.gpu_load else None
        tf_age = None
        if self.tf_age_fn is not None:
            try:
                tf_age = self.tf_age_fn()
            except Exception:  # noqa: BLE001
                tf_age = None
        la = _rd("/proc/loadavg").split()
        s = dict(t=round(now, 2), cpu_total=round(sum(cores) / max(1, len(cores)), 1), cores=cores, freq_mhz=freqs,
                 load=[float(x) for x in la[:3]] if len(la) >= 3 else [], ncpu=self.ncpu, gpu=gpu, temps=temps, rails=rails,
                 mem_used_mb=mem.get("MemTotal", 0) - mem.get("MemAvailable", 0), mem_total_mb=mem.get("MemTotal", 0),
                 tf_age=None if tf_age is None else round(tf_age, 3), top=top_out)
        with self.lock:
            self.latest = s
            self.hist.append((s["t"], s["cpu_total"], s["load"][0] if s["load"] else None, gpu, s["tf_age"]))

    def snapshot(self):
        self.last_req = time.time()
        with self.lock:
            return dict(self.latest, hist=list(self.hist))
