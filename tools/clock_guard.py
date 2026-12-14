#!/usr/bin/env python3
"""时钟跳变守卫（2026-11-04，用户选"软件"）。

这台车主板没有时钟电池：开机先用上次关机时记的时间，联网对上那一下系统时间直接跳（11-04 早上跳了 16 h）。
雷达按系统时间打戳，FAST-LIO 把跳过的时间当成车在动 → 定位飞掉，只能关导航再开。
本程序每秒比一次"系统时间 − 开机后流逝时间"（后者不受改时间影响），差值突然变了 = 时钟跳了：
  导航开着 → ① 关导航（底盘驱动跟着退出，底盘心跳保护让车停下）→ ② 停捡垃圾（臂按 trash_stop.sh 的流程缓停）
             → ③ 重开导航（定位从"上次位置"重新找）→ ④ 原来开着捡垃圾就按原参数重开，强制 autostart:=false（待命，不会自己出发）。
  导航没开 → 只记一笔。正在建图 / 换图 → 不动（建图那段多半已坏，记下来让人重建），只记一笔。
日志：~/.ros/clock_guard.log；状态：~/.ros/clock_guard.json（最近一次跳变和处理结果）。
测试用：FW_HOME 换家目录；FW_GUARD_FAKE_OFFSET 文件里的秒数会加到测得的差值上（假装时钟跳了）。"""
import fcntl
import json
import os
import pathlib
import subprocess
import sys
import time

HOME = pathlib.Path(os.environ.get("FW_HOME", str(pathlib.Path.home())))
ROS = HOME / ".ros"
NAV_PID, TRASH_PID, MAP_PID = ROS / "fwmid_nav.pid", ROS / "trash_real.pid", ROS / "fw_map" / "mapping.pid"
MAP_LOCK, NAV_LOG = ROS / "fw_map" / "lock", ROS / "fwmid_nav.log"
LOG, STATUS = ROS / "clock_guard.log", ROS / "clock_guard.json"
WEB_T = HOME / "fw_mid_ws2/src/fwmid_web/tools"
TRASH_T = HOME / "fw_mid_ws2/src/fwmid_trash/tools"
JUMP_S = float(os.environ.get("FW_JUMP_S", "1.5"))      # 超过这么多秒算跳变（对时后的正常微调远小于 1 s）
FAKE = os.environ.get("FW_GUARD_FAKE_OFFSET")
NAV_READY_S = 180


def log(msg):
    line = time.strftime("%m-%d %H:%M:%S ") + msg
    print(line, flush=True)
    try:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass


def offset():
    o = time.time() - time.monotonic()
    if FAKE:
        try:
            o += float(pathlib.Path(FAKE).read_text().strip() or 0)
        except (OSError, ValueError):
            pass
    return o


def cmdline(pid):
    try:
        return pathlib.Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
    except OSError:
        return []


def pid_of(pid_file, token):
    """pid 文件里的进程还活着且命令行带 token（开机后旧 pid 可能被别的程序占了）→ pid，否则 None"""
    try:
        pid = int(pid_file.read_text().strip())
    except (OSError, ValueError):
        return None
    return pid if token in cmdline(pid) else None      # 命令行里某一项正好是 token（不认子串：别把带这个字的 grep / ssh 命令当成导航）


def mapping_busy():
    """建图在跑（mapping.pid 活着），或 fw_map.sh 正拿着它的锁（换图 / 存图进行中）"""
    try:
        os.kill(int(MAP_PID.read_text().strip()), 0)
        return True
    except (OSError, ValueError):
        pass
    try:
        with open(MAP_LOCK, "a") as f:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(f, fcntl.LOCK_UN)
        return False
    except BlockingIOError:
        return True
    except OSError:
        return False


def trash_args(pid):
    a = [x.decode(errors="replace") for x in cmdline(pid)]
    if b"trash_real.launch.py" not in cmdline(pid):
        return None
    args = a[a.index("trash_real.launch.py") + 1:]
    args = [x for x in args if x and not x.startswith("autostart:=")]
    return args + ["autostart:=false"]


def sh(script, *args, timeout=150):
    try:
        r = subprocess.run(["bash", str(script), *args], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=timeout)
        out = (r.stdout + r.stderr).strip().splitlines()
        return r.returncode, (out[-1] if out else "")
    except subprocess.TimeoutExpired:
        return 124, f"超时（{timeout} s）"


def group_left(pgid, wait_s):
    """等进程组 pgid 退空；返回还剩的进程（"pid 程序名"），空 = 干净"""
    t0 = time.time()
    while True:
        left = []
        for p in pathlib.Path("/proc").iterdir():
            if not p.name.isdigit():
                continue
            try:
                f = (p / "stat").read_text().rsplit(")", 1)[1].split()
                if int(f[2]) == pgid and f[0] != "Z":
                    exe = (p / "cmdline").read_bytes().split(b"\0")[0].decode(errors="replace")
                    left.append(p.name + " " + pathlib.Path(exe).name)
            except (OSError, IndexError, ValueError):
                pass
        if not left or time.time() - t0 >= wait_s:
            return left
        time.sleep(0.5)


def nav_gone(wait_s=30):
    """导航整组都退干净了：没有 ros2 launch … fw_mid.launch.py，也没有 bt_navigator（命令行按整项比，不认子串）"""
    t0 = time.time()
    while time.time() - t0 < wait_s:
        procs = (cmdline(p.name) for p in pathlib.Path("/proc").iterdir() if p.name.isdigit())
        if not any(b"fw_mid.launch.py" in c or any(x.endswith(b"/bt_navigator") for x in c) for c in procs):
            return True
        time.sleep(1)
    return False


def nav_ready(wait_s=NAV_READY_S):
    t0 = time.time()
    while time.time() - t0 < wait_s:
        try:
            if NAV_LOG.read_text(errors="replace").count("Managed nodes are active") >= 2:
                return True
        except OSError:
            pass
        time.sleep(3)
    return False


def status(**kw):
    try:
        STATUS.write_text(json.dumps(dict(kw, t=time.strftime("%Y-%m-%d %H:%M:%S")), ensure_ascii=False), encoding="utf-8")
    except OSError:
        pass


def handle(jump):
    """返回重开导航那一刻的差值（之后再跳会被下一轮发现），没重开就返回 None"""
    nav = pid_of(NAV_PID, b"fw_mid.launch.py")
    if mapping_busy():
        log(f"时钟跳了 {jump:+.1f} s，但正在建图 / 换图：不动。这次建的图可能有问题，建完请检查或重建")
        status(jump_s=round(jump, 1), action="建图中，未处理")
        return None
    if not nav:
        log(f"时钟跳了 {jump:+.1f} s；导航没开着，不用处理")
        status(jump_s=round(jump, 1), action="导航没开，不用处理")
        return None
    tp = pid_of(TRASH_PID, b"trash_real.launch.py")
    targs = trash_args(tp) if tp else None
    log(f"时钟跳了 {jump:+.1f} s，导航开着（{nav}）→ 关导航让车停下、停捡垃圾、重开导航"
        + (f"、再按原参数开捡垃圾（待命）：{' '.join(targs)}" if targs else "（捡垃圾没开）"))
    status(jump_s=round(jump, 1), action="正在重开导航", busy=True)
    rc, out = sh(WEB_T / "nav_stop.sh", timeout=60)
    log(f"① 关导航：{out}（rc {rc}）")
    # 11-05：nav_stop.sh 只 INT 再 TERM，正在启动中的 controller_server / lifecycle_manager 会不退、变孤儿留在旧进程组里，
    #   和新导航同名 → 新导航的生命周期管理器卡住。按整个旧进程组等 15 s，还有剩的就 KILL
    left = group_left(nav, 15)
    if left:
        log(f"   旧导航进程组 {nav} 还剩 {len(left)} 个（{', '.join(left[:4])}）→ KILL")
        try:
            os.killpg(nav, 9)
        except OSError:
            pass
        left = group_left(nav, 5)
        if left:
            log(f"✘ KILL 后旧导航组还剩 {', '.join(left[:4])}，不重开（要人看）")
            status(jump_s=round(jump, 1), action="旧导航进程没杀干净，没重开", busy=False)
            return None
    subprocess.run(["bash", "-c", "source /opt/ros/humble/setup.bash && fastdds shm clean"], capture_output=True, timeout=30)
    if tp:
        rc, out = sh(TRASH_T / "trash_stop.sh", timeout=60)
        log(f"② 停捡垃圾：{out}（rc {rc}）")
    if not nav_gone():
        log("✘ 导航 30 s 没停干净，不重开（要人看：网页关导航再开导航）")
        status(jump_s=round(jump, 1), action="导航没停干净，没重开", busy=False)
        return None
    o_start = offset()
    rc, out = sh(WEB_T / "nav_start.sh", timeout=60)
    log(f"③ 重开导航：{out}（rc {rc}）")
    ready = nav_ready()
    log("   导航就绪" if ready else f"   ⚠ {NAV_READY_S} s 没等到 Nav2 两个管理器就绪（看 ~/.ros/fwmid_nav.log）")
    if targs:
        rc, out = sh(TRASH_T / "trash_start.sh", *targs, timeout=150)
        log(f"④ 重开捡垃圾（待命）：{out}（rc {rc}）")
    status(jump_s=round(jump, 1), action="已重开导航" + ("和捡垃圾（待命）" if targs else ""), nav_ready=ready, busy=False)
    return o_start


def main():
    log(f"时钟守卫启动（跳变门槛 {JUMP_S} s，家目录 {HOME}）")
    prev = offset()
    while True:
        time.sleep(1.0)
        cur = offset()
        jump = cur - prev
        if abs(jump) > JUMP_S:
            o = handle(jump)
            prev = o if o is not None else cur
        else:
            prev = cur


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
