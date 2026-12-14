#!/bin/bash
# 在机器人上开"车头小摄像头认垃圾"（后台；重复运行不会开第二份）。只用摄像头，不动车、不动臂。参数透传给 launch（例：cam_z:=0.28）
PID=~/.ros/front_det.pid; LOG=~/.ros/front_det.log; mkdir -p ~/.ros
if [ -f $PID ] && kill -0 -- -$(cat $PID) 2>/dev/null; then echo "已经在跑（进程组 $(cat $PID)）"; exit 0; fi
source /opt/ros/humble/setup.bash; source ~/fw_mid_ws2/install/setup.bash
[ -f ~/ros_extras/setup.bash ] && source ~/ros_extras/setup.bash   # 59 车：vision_msgs 来自 ros_extras overlay（598 是系统装的）
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1
setsid nohup ros2 launch fwmid_trash front_det.launch.py "$@" > $LOG 2>&1 < /dev/null &
echo $! > $PID; sleep 8
grep -E "车头识别|Error|error|打不开|Traceback" $LOG | head -5; echo "进程组 $(cat $PID)，日志 $LOG"
