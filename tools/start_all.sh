#!/bin/bash
# FW-mid 一键启动（重启后跑这一个）：导航（底盘+雷达+定位+Nav2+rviz）→ 网页 8090 → 捡垃圾（待命模式）
#   用法：bash ~/start_all.sh                # 全套
#         bash ~/start_all.sh --no-web       # 不起网页
#         bash ~/start_all.sh --no-trash     # 只起导航
#         bash ~/start_all.sh look_only:=true serve:=false   # 其余参数原样透传给捡垃圾
#   已经在跑的会跳过（看 ~/.ros/*.pid）。启动导航时底盘会从驻车 X 形摆正（轮子各转一下）——正常。
source /opt/ros/humble/setup.bash
[ -f ~/ros_extras/setup.bash ] && source ~/ros_extras/setup.bash   # 59 车：vision_msgs 来自 ros_extras overlay（598 是系统装的）
source ~/fw_mid_ws2/install/setup.bash
# 10-28：机械臂自身过滤（robot_self_filter + filters）在 ~/ext_ws；没有也不影响导航（bringup 会跳过，避障用原始点云）
[ -f ~/ext_ws/install/local_setup.bash ] && source ~/ext_ws/install/local_setup.bash
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1
set -u            # 放在 source 之后：ROS 的 setup.bash 里有未定义变量，先 set -u 会直接报错退出

WANT_WEB=1; WANT_TRASH=1; WANT_RVIZ=0; TRASH_ARGS=()   # 10-20：rviz 默认关（它会把一个核吃到 95%+，CAN 就是在那一刻断的）
for a in "$@"; do
  case "$a" in
    --no-web)   WANT_WEB=0 ;;
    --rviz)     WANT_RVIZ=1 ;;
    --no-trash) WANT_TRASH=0 ;;
    -h|--help)  sed -n '2,9p' "$0"; exit 0 ;;
    *)          TRASH_ARGS+=("$a") ;;
  esac
done
[ ${#TRASH_ARGS[@]} -eq 0 ] && TRASH_ARGS=(model:=m look_only:=false arm:=true conf:=0.20 serve:=true direct:=2.5)

NAV_PID=~/.ros/fwmid_nav.pid; NAV_LOG=~/.ros/fwmid_nav.log
WEB_PID=~/.ros/fwmid_web.pid; WEB_LOG=~/.ros/fwmid_web.log
mkdir -p ~/.ros
# 只认"这个 pid 还活着 **而且** 命令行对得上"——重启后旧 pid 可能被别的程序占着，
# 光 kill -0 会误判"已经在跑"从而不起（noVNC 那个脚本就踩过这个坑，见总交接）
alive() {
  local f="$1" kw="$2" p
  [ -f "$f" ] || return 1
  p=$(cat "$f" 2>/dev/null) || return 1
  kill -0 "$p" 2>/dev/null || return 1
  tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -q "$kw"
}

echo "== 1/3 导航（底盘、雷达、定位、Nav2、rviz）"
if alive "$NAV_PID" "fw_mid.launch.py"; then
  echo "   已经在跑（pid $(cat "$NAV_PID")），跳过"
else
  # 10-27：导航进程用大共享内存段的 Fast-DDS 配置（点云 1.8 MB/帧，默认 0.5 MB 段放不下 → 丢帧 → fast-lio TF 断）。
  #   ROS_LOCALHOST_ONLY=0 + 配置文件里 UDP 只绑 127.0.0.1（效果同 localhost-only；=1 时 rmw 会盖掉大段）。回退：删掉这两个变量
  setsid nohup env DISPLAY=:0 FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/fw_tools/fastdds_large_shm.xml ROS_LOCALHOST_ONLY=0 ros2 launch fw_mid_nav fw_mid.launch.py rviz:=$([ "$WANT_RVIZ" = 1 ] && echo true || echo false) > "$NAV_LOG" 2>&1 < /dev/null &
  echo $! > "$NAV_PID"
  echo "   已启动（pid $(cat "$NAV_PID")），等 Nav2 两个管理器 + 定位就绪（最多 3 分钟）…"
  ok=0
  for i in $(seq 1 60); do
    sleep 3
    n=$(grep -c 'Managed nodes are active' "$NAV_LOG" 2>/dev/null || true)
    n=${n:-0}
    if [ "$n" -ge 2 ] 2>/dev/null; then
      if timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q Translation; then ok=1; break; fi
    fi
  done
  if [ $ok = 1 ]; then
    echo "   导航 + 定位就绪"
  else
    echo "   ⚠ 3 分钟没齐：看一下 rviz，点「2D Pose Estimate」给个初始位置（日志 $NAV_LOG）"
  fi
fi

# 10-20 补：map_server 有时卡在 inactive（启动时 lifecycle 的 change_state 超时，之后不重试）
#   → /map 不发 → 全局代价地图只剩 50x50 空白网格 → 规划器报 "Starting point in lethal"、
#   车道点全"跳过车身放不下的"、抓取"找不到能停车的站位"。激活一下就好。
mk=$(/usr/bin/python3 "$HOME/fw_tools/boot_lifecycle.py" /map_server 2>/dev/null | awk '{print $1}')
if [ "${mk:-none}" = "inactive" ]; then
  echo "   map_server 卡在 $mk，正在激活…"
  /usr/bin/python3 "$HOME/fw_tools/boot_lifecycle.py" /map_server activate > /dev/null 2>&1
  sleep 2
  echo "   map_server 现在：$(/usr/bin/python3 "$HOME/fw_tools/boot_lifecycle.py" /map_server 2>/dev/null | awk '{print $1}')"
fi

echo "== 2/3 网页客户端（rosbridge 9090 + 页面 8090）"
if [ "$WANT_WEB" = 0 ]; then
  echo "   跳过（--no-web）"
elif alive "$WEB_PID" "web.launch.py"; then
  echo "   已经在跑（pid $(cat "$WEB_PID")），跳过"
else
  setsid nohup ros2 launch fwmid_web web.launch.py > "$WEB_LOG" 2>&1 < /dev/null &
  echo $! > "$WEB_PID"
  sleep 5
  echo "   8090: $(curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:8090/ 2>/dev/null)（200 = 好了）"
fi

echo "== 3/3 捡垃圾（待命模式，臂只在收到指令时动）"
if [ "$WANT_TRASH" = 0 ]; then
  echo "   跳过（--no-trash）"
else
  bash ~/fw_mid_ws2/src/fwmid_trash/tools/trash_start.sh "${TRASH_ARGS[@]}"
fi

echo
echo "== 收尾检查"
echo -n "   can0 收/发："; echo "$(cat /sys/class/net/can0/statistics/rx_packets 2>/dev/null)/$(cat /sys/class/net/can0/statistics/tx_packets 2>/dev/null)"
echo "   底盘状态请在控制页面检查。"
echo "   下一步：浏览器开 http://192.168.x.x:8090/ ，点「开始」。"
