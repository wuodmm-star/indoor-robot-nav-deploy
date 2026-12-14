#!/bin/bash
# 在机器人上启动网页客户端（rosbridge 9090 + rosapi + 页面 8090），后台运行；重复运行不会开第二份。
# 浏览器：同一局域网 http://192.168.x.x:8090/ ；本机（经 SSH 桥）先转发端口再开 http://localhost:8090/
PID=~/.ros/fwmid_web.pid; LOG=~/.ros/fwmid_web.log; mkdir -p ~/.ros
# Validate identity: a PID from the previous boot may now belong to another process.
if /usr/bin/python3 - "$PID" <<'PYCHECK'
import pathlib, sys
try:
    pid = int(pathlib.Path(sys.argv[1]).read_text().strip())
    args = pathlib.Path('/proc/%d/cmdline' % pid).read_bytes().split(b'\0')
    assert b'launch' in args and b'fwmid_web' in args and b'web.launch.py' in args
except (OSError, ValueError, AssertionError):
    raise SystemExit(1)
PYCHECK
then
    echo "已经在跑（进程组 $(cat "$PID")）"; exit 0
fi
source /opt/ros/humble/setup.bash; source ~/fw_mid_ws2/install/setup.bash
[ -f ~/ros_extras/setup.bash ] && source ~/ros_extras/setup.bash   # 59 车：vision_msgs 来自 ros_extras overlay（598 是系统装的）
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1      # 和 ~/.bashrc 里导航用的一致
setsid nohup ros2 launch fwmid_web web.launch.py > $LOG 2>&1 < /dev/null &
echo $! > $PID; sleep 4
grep -E "网页客户端|Rosbridge WebSocket server started|ERROR|Error" $LOG | head -5; echo "进程组 $(cat $PID)，日志 $LOG"
