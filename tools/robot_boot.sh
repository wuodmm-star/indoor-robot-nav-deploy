#!/bin/bash
# Start services only. Patrol remains IDLE; arm initialization is deferred.
set -e
mkdir -p "$HOME/.ros"
for i in $(seq 1 60); do
    [ -e /sys/class/net/can0 ] && [ "$(cat /sys/class/net/can0/operstate)" = up ] && break
    sleep 1
done
if [ ! -e /sys/class/net/can0 ] || [ "$(cat /sys/class/net/can0/operstate)" != up ]; then
    echo 'CAN interface is not ready; robot startup aborted.' >&2
    exit 1
fi
# 11-02：这台车的硬件时钟没电池（开机是 1970），先退回上次记录的时间，联网对时才一下拨到现在。
#   雷达用系统时间打戳，FAST-LIO 跑着时钟一跳位姿就飞（11-02 14:29 跳 18 分钟，定位飞到 26 km 外）。对上时间再起；最多等 10 分钟（11-05 起：那天对时用了 7 分钟，等 5 分钟不够，导航先起、对时一跳只能靠守卫重开）。
for i in $(seq 1 600); do
    [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ] && { echo "时钟已对时（等了 $i s）"; break; }
    sleep 1
done
[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ] || echo "警告：等 10 分钟仍没对上时间，照常启动；之后对时跳变会让定位飞掉，届时要关导航再开导航" >&2
bash "$HOME/start_all.sh" --no-web model:=m look_only:=false arm:=true conf:=0.20 serve:=true direct:=2.5 \
    warm_on_start:=false autostart:=false station_alignment:=true
# Fail visibly if an entry point exited immediately. Never issue motion here.
/usr/bin/python3 - <<'PY'
from pathlib import Path
checks = [('fwmid_nav.pid', b'fw_mid.launch.py'), ('trash_real.pid', b'trash_real.launch.py')]
for filename, token in checks:
    pid = int((Path.home()/'.ros'/filename).read_text())
    args = Path('/proc/%d/cmdline' % pid).read_bytes().split(b'\0')
    if token not in args:
        raise SystemExit('Launch not running: ' + filename)
print('Navigation and pickup services running. Automatic patrol disabled.')
PY
