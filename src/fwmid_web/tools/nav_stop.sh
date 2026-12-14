#!/bin/bash
# 关 nav_start.sh 开的导航（按进程组；先 Ctrl+C 再 TERM）。终端里用 fwmid 开的不归它管。
PID=~/.ros/fwmid_nav.pid
[ -f $PID ] || { echo "没有网页开的导航（终端里开的请在那个终端 Ctrl+C）"; exit 0; }
kill -INT -- -$(cat $PID) 2>/dev/null; for i in $(seq 1 20); do kill -0 -- -$(cat $PID) 2>/dev/null || break; sleep 0.5; done
kill -0 -- -$(cat $PID) 2>/dev/null && kill -TERM -- -$(cat $PID); rm -f $PID; echo "导航已关"
# 10-27：停完清掉没人用的 Fast-DDS 共享内存段（部署文档"DDS 僵尸共享内存"：频繁重启后定位起不来；我们用 16 MB 段）
source /opt/ros/humble/setup.bash; fastdds shm clean > /dev/null 2>&1 || true
[ -f ~/ros_extras/setup.bash ] && source ~/ros_extras/setup.bash   # 59 车：vision_msgs 来自 ros_extras overlay（598 是系统装的）
