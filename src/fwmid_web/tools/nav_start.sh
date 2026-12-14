#!/bin/bash
# 开导航（= 别名 fwmid：底盘 + 雷达 + FAST-LIO + 3D 定位 + Nav2 + 窄门，rviz 开在机器人桌面 :0）。后台；网页"一键控制"调它。
PID=~/.ros/fwmid_nav.pid; LOG=~/.ros/fwmid_nav.log; mkdir -p ~/.ros
if [ -f $PID ] && kill -0 -- -$(cat $PID) 2>/dev/null; then echo "导航已经在跑（进程组 $(cat $PID)）"; exit 0; fi
source /opt/ros/humble/setup.bash
[ -f ~/ros_extras/setup.bash ] && source ~/ros_extras/setup.bash   # 59 车：vision_msgs 来自 ros_extras overlay（598 是系统装的）
[ -f ~/lidarloc_ws/install/setup.bash ] && source ~/lidarloc_ws/install/setup.bash
source ~/fw_mid_ws2/install/setup.bash
# 11-02：定位（localizer + 适配节点）和臂自身过滤都在 ~/ext_ws；不 source 就只有 2D 地图、没有 map 坐标系，点自动定位也没用
[ -f ~/ext_ws/install/local_setup.bash ] && source ~/ext_ws/install/local_setup.bash
# 10-27：和 start_all.sh 一致——Fast-DDS 16 MB 共享内存（点云 7.6→9.6 Hz、TF 断档 56→0），否则网页开的导航没有这个修复
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/fw_tools/fastdds_large_shm.xml DISPLAY=:0
setsid nohup ros2 launch fw_mid_nav fw_mid.launch.py rviz:=false > $LOG 2>&1 < /dev/null &
echo $! > $PID; echo "导航已启动（进程组 $(cat $PID)，日志 $LOG）"
