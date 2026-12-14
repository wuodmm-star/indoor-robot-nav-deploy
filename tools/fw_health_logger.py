#!/usr/bin/env python3
"""FW-mid 供电/温度/负载常驻记录（2026-10-27，验收任务书前置条件"查清车自己重启的原因"）。
车 10-22~10-27 反复无日志突然停机（last -x 全是 crash、syslog 戛然而止、pstore 空）→ 怀疑供电跌落或硬死机。
每 0.5 s 一行 CSV 到 ~/fw_runs/health/health_YYYYMMDD.csv，每行 fsync：断电那一刻之前的电压/电流/温度留得住。
列：时间, 各 INA3221 通道的电压 mV / 电流 mA（VDD_GPU_SOC 通道电压 = 模块输入母线）, 各温区 m°C,
    12 核平均频率 MHz, 1 分钟负载, can0 收包数。只读 sysfs/proc，不依赖 ROS。"""
import glob
import os
import time

OUT = os.path.expanduser("~/fw_runs/health")


def rd(path, default=""):
    try:
        with open(path) as f:
            return f.read().strip()
    except (OSError, TypeError, ValueError):   # cv0~2 温区没上电时读返回 EAGAIN，文本读会抛 TypeError
        return default


def rails():
    out = {}
    for d in glob.glob("/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*"):
        for lab in glob.glob(d + "/in*_label"):
            n = lab.rsplit("/in", 1)[1].split("_")[0]
            name = rd(lab)
            if name.startswith("sum"):
                continue
            out[name] = (rd("%s/in%s_input" % (d, n)), rd("%s/curr%s_input" % (d, n)))
    return out


ZONES = sorted(glob.glob("/sys/devices/virtual/thermal/thermal_zone*"))
ZNAMES = [rd(z + "/type") for z in ZONES]
CPUS = sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"))


def main():
    os.makedirs(OUT, exist_ok=True)
    day, f = None, None
    names = sorted(rails())
    header = ["time"] + ["%s_mV,%s_mA" % (n, n) for n in names] + ["T_" + z for z in ZNAMES] + ["cpu_MHz", "load1", "can0_rx"]
    while True:
        d = time.strftime("%Y%m%d")
        if d != day:
            if f:
                f.close()
            path = os.path.join(OUT, "health_%s.csv" % d)
            new = not os.path.exists(path)
            f = open(path, "a", buffering=1)
            if new:
                f.write(",".join(header) + "\n")
            f.write("# start %s pid %d\n" % (time.strftime("%H:%M:%S"), os.getpid()))
            day = d
        r = rails()
        fr = [int(rd(c, "0") or 0) for c in CPUS]
        row = [time.strftime("%H:%M:%S.") + "%03d" % (int(time.time() * 1000) % 1000)]
        for n in names:
            v, i = r.get(n, ("", ""))
            row += [v, i]
        row += [rd(z + "/temp") for z in ZONES]
        row += [str(int(sum(fr) / max(1, len(fr)) / 1000)), rd("/proc/loadavg").split(" ")[0],
                rd("/sys/class/net/can0/statistics/rx_packets")]
        f.write(",".join(row) + "\n")
        f.flush()
        os.fsync(f.fileno())
        time.sleep(0.5)


if __name__ == "__main__":
    main()
