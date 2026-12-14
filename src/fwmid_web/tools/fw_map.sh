#!/bin/bash
# 手机网页「建图」后台（2026-11-01）。网页服务 POST /api/mapping 用 setsid 起它（独立会话：网页刷新 / 服务重启不影响），
# 进度写 ~/.ros/fw_map/state.json，网页 GET /api/mapping 读。同一时间只跑一条（flock）。
#
#   fw_map.sh start          关捡垃圾、关导航 → 起建图（~/maps/new_<日期_时分>，不开 rviz，录原始包）。车由人用遥控器开
#   fw_map.sh save           存图：3D（FAST-LIO /map_save）+ 2D（map_saver_cli）+ 3D 平移到地图系 + 缩略图。建图不停，可接着开、再存覆盖
#   fw_map.sh finish         save 成功后 stop
#   fw_map.sh stop [discard] 结束建图：先收尾录包（等 metadata.yaml）→ 整组 INT → TERM → KILL。discard = 这次不要了（目录留着、标 DISCARDED，列表里不显示）
#   fw_map.sh apply <目录>   导航换用 ~/maps/<目录>（new_*）：复制 2D 成 ~/maps/fw_<日期>.pgm/yaml → 改导航默认图（fw_map_cfg.py）→
#                            旧图坐标的操作区 / 任务 / 队列 / 上次位置收进 ~/.ros/fw_map_state/<旧图>/，新图以前存过的放回来 → 重启导航（原来开着捡垃圾就重开）
#
# 建图步骤同 10-31 手工那次（mapping.launch.py 顶上的说明）。车上不删文件：放弃的图、旧状态都是挪走 / 做标记。
FW_HOME=${FW_HOME:-$HOME}
export FW_SRC=${FW_SRC:-$FW_HOME/fw_mid_ws2/src}   # fw_map_cfg.py 改哪份导航配置
TOOLS=$(cd "$(dirname "$0")" && pwd)
TRASH_T=${FW_TRASH_T:-$FW_HOME/fw_mid_ws2/src/fwmid_trash/tools}
MAPS=$FW_HOME/maps
SD=$FW_HOME/.ros/fw_map; STATE=$SD/state.json; MPID=$SD/mapping.pid
STASH=$FW_HOME/.ros/fw_map_state
NAV_LOG=$FW_HOME/.ros/fwmid_nav.log
BUSY_STATES="PATROL FOUND APPROACH ARRIVE OBSERVE GRASP PLACE"
MAP_FILES=(fwmid_trash/trash_zone.json fwmid_trash/waypoint_mission.json fwmid_trash/trash_queue.json fwmid_trash/trash_candidates.json
           fwmid_trash/plan_selected.json fw_last_loc_pose.txt)    # 都是旧图坐标里的位置（相对 ~/.ros），换图时跟着图走
DEFAULT_TRASH_ARGS="model:=m look_only:=false arm:=true conf:=0.20 serve:=true direct:=2.5"   # = start_all.sh
mkdir -p "$SD"

if [ -z "$FW_NO_SOURCE" ]; then
  source /opt/ros/humble/setup.bash; source "$FW_HOME/fw_mid_ws2/install/setup.bash"
  [ -f "$FW_HOME/ext_ws/install/local_setup.bash" ] && source "$FW_HOME/ext_ws/install/local_setup.bash"
fi
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1

ts() { date +%H:%M:%S; }
st() {   # st k=v ...：合并写进 state.json（原子替换）；v = null/true/false/数字/字符串
  python3 - "$STATE" "$@" <<'PY'
import json, os, sys, time
p = sys.argv[1]
try:
    s = json.load(open(p, encoding="utf-8"))
except Exception:
    s = {}
for kv in sys.argv[2:]:
    k, v = kv.split("=", 1)
    if v == "null": v = None
    elif v in ("true", "false"): v = v == "true"
    elif v.lstrip("-").isdigit(): v = int(v)
    s[k] = v
s["t_update"] = round(time.time(), 1)
tmp = p + ".tmp"
json.dump(s, open(tmp, "w", encoding="utf-8"), ensure_ascii=False)
os.replace(tmp, p)
PY
}
st_get() { python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get(sys.argv[2]) or '')" "$STATE" "$1" 2>/dev/null; }
say() { echo "[$(ts)] $*"; st msg="$*"; }
group_alive() { [ -f "$1" ] && kill -0 -- -"$(cat "$1")" 2>/dev/null; }
mapping_alive() { group_alive "$MPID"; }
real_phase() { mapping_alive && echo mapping || echo idle; }
fail() { echo "[$(ts)] ✘ $*"; st msg="$*" ok=false phase="$(real_phase)" step=""; exit 1; }
trash_state() {
  curl -s --max-time 4 http://127.0.0.1:8090/api/live | python3 -c "
import sys, json
try:
    j = json.load(sys.stdin); t = j.get('trash'); t = json.loads(t) if isinstance(t, str) else t; print((t or {}).get('state') or 'NONE')
except Exception:
    print('UNKNOWN')"
}
check_trash_idle() {
  local s; s=$(trash_state)
  for b in $BUSY_STATES; do [ "$s" = "$b" ] && fail "车正在捡垃圾（$s）：先在网页上点「停止」，车停下再来"; done
  if [ "$s" = UNKNOWN ] && pgrep -f "[t]rash_picker" >/dev/null; then fail "看不到捡垃圾的状态（网页服务没回应），不敢动"; fi
}
check_nav_ours() {   # 导航是终端里开的（没有 pid 文件）→ 这里关不掉
  if pgrep -f "[f]w_mid.launch.py" >/dev/null && ! group_alive "$FW_HOME/.ros/fwmid_nav.pid"; then
    fail "导航是在终端里开的（不是一键 / 网页开的）：请先在那个终端按 Ctrl+C，再来"
  fi
}
nav_gone() {
  local i
  for i in $(seq 1 40); do pgrep -f "[f]w_mid.launch.py|[b]t_navigator|[c]md_vel_to_ctrl_cmd|[y]hs_can" >/dev/null || return 0; sleep 1; done
  return 1
}
have_topic_pub() { timeout 10 ros2 topic info "$1" 2>/dev/null | grep -q "Publisher count: [1-9]"; }
have_service() { timeout 10 ros2 service list 2>/dev/null | grep -qx "$1"; }
fresh() { [ -f "$1" ] && [ "$(stat -c %Y "$1")" -ge "$2" ]; }

CMD=$1; ARG=$2
case "$CMD" in start|save|finish|stop|apply) ;; *) sed -n '2,15p' "$0"; exit 2;; esac
# 锁：fd 9。起长期运行的程序（建图 / 导航 / 捡垃圾）时一律 9>&-，不然它们继承这把锁、建图一开始后面的命令全被拒
exec 9>"$SD/lock"
flock -n 9 || { echo "[$(ts)] 另一条建图命令还在跑"; exit 1; }
st busy=true cmd="$CMD" cmd_pid=$$ t_cmd="$(date +%s)" ok=null step=""
trap 'st busy=false' EXIT
echo "[$(ts)] ===== $CMD $ARG"

cmd_start() {
  mapping_alive && fail "已经在建图了（$(st_get dir)）"
  check_trash_idle; check_nav_ours
  local free; free=$(df --output=avail -BG "$MAPS" 2>/dev/null | tail -1 | tr -dc 0-9)
  [ "${free:-0}" -ge "${FW_MIN_FREE_GB:-20}" ] || fail "硬盘只剩 ${free:-?} GB（建图录包约 1.5 GB/分钟），先腾点地方"
  local name O k=2
  name=new_$(date +%Y%m%d_%H%M); O=$MAPS/$name
  while [ -e "$O" ]; do O=$MAPS/${name}_$k; k=$((k + 1)); done
  name=$(basename "$O")
  st phase=starting dir="$name" t_start=null saved_at=null
  st step="关捡垃圾、关导航"; say "关捡垃圾、关导航（建图要用雷达和底盘）"
  bash "$TRASH_T/trash_stop.sh" 2>&1 | tail -1
  bash "$TOOLS/nav_stop.sh" 2>&1 | tail -1
  nav_gone || fail "导航没停干净，不敢起建图：$(pgrep -af '[f]w_mid.launch.py|[b]t_navigator|[c]md_vel_to_ctrl_cmd|[y]hs_can' | cut -c1-80 | head -3)"
  mkdir -p "$O"
  st step="起建图程序"; say "起建图程序（底盘、雷达、FAST-LIO、slam_toolbox、录包）：车轮会摆正一下"
  ( export ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE=$FW_HOME/fw_tools/fastdds_large_shm.xml DISPLAY=:0
    setsid nohup ros2 launch fw_mid_nav mapping.launch.py out_dir:="$O" rviz:=false > "$O/mapping.log" 2>&1 < /dev/null 9>&- &
    echo $! > "$MPID" )
  st t_start="$(date +%s)"
  local i
  for i in $(seq 1 45); do
    sleep 2
    mapping_alive || fail "建图程序自己退出了：$(tail -3 "$O/mapping.log" | cut -c1-160 | tr '\n' ' ')"
    have_topic_pub /map && have_service /map_save && break
  done
  have_topic_pub /map || fail "等了 90 秒还没出 2D 图（/map）：$(grep -a -E 'ERROR|Error|error' "$O/mapping.log" | tail -2 | cut -c1-160 | tr '\n' ' ')"
  st phase=mapping step="" ok=true
  say "建图开始了（$name）。用遥控器慢慢开，把要用的地方都走到，最后回到起点附近；然后点「保存并结束」"
}

do_save() {
  mapping_alive || fail "没在建图"
  local d O t0 r
  d=$(st_get dir); O=$MAPS/$d; [ -n "$d" ] && [ -d "$O" ] || fail "找不到这次建图的目录（$d）"
  t0=$(date +%s)
  st phase=saving step="存 3D 点云图"; say "存 3D 点云图（大的场地要 1~2 分钟）…"
  r=$(timeout 300 ros2 service call /map_save std_srvs/srv/Trigger 2>&1 | tail -2 | tr '\n' ' ')
  fresh "$O/site_3d_camera_init.pcd" $((t0 - 1)) || fail "3D 图没存出来：${r:0:200}"
  st step="存 2D 平面图"; say "存 2D 平面图…"
  r=$(timeout 60 ros2 run nav2_map_server map_saver_cli -f "$O/site" 2>&1 | tail -3 | tr '\n' ' ')
  fresh "$O/site.pgm" $((t0 - 1)) && fresh "$O/site.yaml" $((t0 - 1)) || fail "2D 图没存出来：${r:0:200}"
  st step="3D 图挪到地图坐标"; say "3D 图挪到地图坐标（平移 0.28, 0, 0.355）…"
  r=$(timeout 300 pcl_transform_point_cloud "$O/site_3d_camera_init.pcd" "$O/site_3d.pcd" -trans 0.28,0,0.355 2>&1 | tail -2 | tr '\n' ' ')
  fresh "$O/site_3d.pcd" $((t0 - 1)) || fail "3D 图平移失败：${r:0:200}"
  st step="出缩略图"
  python3 "$TOOLS/fw_map_meta.py" "$O" > /dev/null 2>&1 || echo "[$(ts)] 缩略图没出来（不影响用）"
  st phase=mapping step="" saved_at="$(date +%s)" ok=true
  say "图已存好（$d）：2D $(du -h "$O/site.pgm" | cut -f1)、3D $(du -h "$O/site_3d.pcd" | cut -f1)"
}

do_stop() {
  local discard=$1 P O d i bagp
  d=$(st_get dir); O=$MAPS/$d
  if ! mapping_alive; then rm -f "$MPID"; st phase=idle step="" ok=true; say "建图程序本来就没在跑"; return 0; fi
  P=$(cat "$MPID")
  st phase=stopping step="收尾录包"; say "结束建图：先收尾录包…"
  bagp=$(pgrep -g "$P" -f "ros2 bag record" | head -1)
  if [ -n "$bagp" ]; then
    kill -TERM "$bagp" 2>/dev/null
    for i in $(seq 1 40); do [ -f "$O/bag_parent/raw/metadata.yaml" ] && break; sleep 1; done
    [ -f "$O/bag_parent/raw/metadata.yaml" ] && echo "[$(ts)] 录包已收尾（$(du -sh "$O/bag_parent/raw" 2>/dev/null | cut -f1)）" || echo "[$(ts)] ⚠ 录包 40 秒没收尾（包可能不完整，不影响图）"
  fi
  st step="停建图程序"
  kill -INT -- -"$P" 2>/dev/null
  for i in $(seq 1 30); do kill -0 -- -"$P" 2>/dev/null || break; sleep 0.5; done
  kill -0 -- -"$P" 2>/dev/null && { kill -TERM -- -"$P" 2>/dev/null; for i in $(seq 1 30); do kill -0 -- -"$P" 2>/dev/null || break; sleep 0.5; done; }
  kill -0 -- -"$P" 2>/dev/null && { echo "[$(ts)] 还有没退的，强制结束：$(pgrep -g "$P" -a | cut -c1-80 | tr '\n' ';')"; kill -KILL -- -"$P" 2>/dev/null; sleep 1; }
  rm -f "$MPID"
  fastdds shm clean > /dev/null 2>&1 || true
  [ "$discard" = discard ] && [ -d "$O" ] && { echo "网页点了放弃 $(date '+%F %T')" > "$O/DISCARDED"; }
  st phase=idle step="" ok=true
  if [ "$discard" = discard ]; then say "已放弃这次建图（目录 $d 留着、标了 DISCARDED）"
  elif [ -n "$(st_get saved_at)" ] && [ -f "$O/site.pgm" ]; then say "建图结束，图在 $d。点「用这张图导航」就换上"
  else say "建图结束（这次没存图）"; fi
}

stash_swap() {   # $1 = 旧图 key，$2 = 新图 key
  local cur=$1 new=$2 f src n=0 m=0
  if [ -n "$cur" ]; then
    [ -d "$STASH/$cur" ] && mv "$STASH/$cur" "$STASH/$cur.old_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$STASH/$cur"
    for f in "${MAP_FILES[@]}"; do
      [ -f "$FW_HOME/.ros/$f" ] || continue
      mkdir -p "$(dirname "$STASH/$cur/$f")"; mv "$FW_HOME/.ros/$f" "$STASH/$cur/$f"; n=$((n + 1))
    done
    echo "$(date '+%F %T') 换图（$cur → $new）时从 ~/.ros 收进来的：旧图 $cur 坐标里的位置。换回 $cur 时 fw_map.sh 会自动放回去。" > "$STASH/$cur/README.txt"
  fi
  src=$STASH/$new
  [ -d "$src" ] || { [ "$new" = fw_20261014b ] && [ -d "$FW_HOME/.ros/old_map_fw_20261014b_20261031" ] && src=$FW_HOME/.ros/old_map_fw_20261014b_20261031; }   # 10-31 手工换图时收的
  if [ -d "$src" ]; then
    for f in "${MAP_FILES[@]}"; do
      [ -f "$src/$f" ] || continue
      mkdir -p "$(dirname "$FW_HOME/.ros/$f")"; cp -p "$src/$f" "$FW_HOME/.ros/$f"; m=$((m + 1))
    done
  fi
  echo "[$(ts)] 旧图 ${cur:-?} 的 $n 个文件收进 $STASH/$cur；新图 $new 以前存的放回 $m 个"
}

wait_nav_ready() {
  local i n
  for i in $(seq 1 60); do
    sleep 3
    n=$(grep -c 'Managed nodes are active' "$NAV_LOG" 2>/dev/null); n=${n:-0}
    [ "$n" -ge 2 ] 2>/dev/null && return 0
  done
  return 1
}

do_apply() {
  local d=$1 O key cur was_trash targs out
  [[ "$d" =~ ^new_[A-Za-z0-9_]+$ ]] || fail "图的目录名不对（$d）"
  O=$MAPS/$d
  mapping_alive && fail "还在建图：先「结束建图」"
  check_trash_idle; check_nav_ours
  for f in site.pgm site.yaml site_3d.pcd; do [ -f "$O/$f" ] || fail "这张图缺 $f（没存完？）"; done
  key=fw_${d#new_}
  cur=$(python3 "$TOOLS/fw_map_cfg.py" get | python3 -c "import json,sys; print(json.load(sys.stdin)['key'])") || fail "读不出导航现在用的图"
  st phase=applying dir="$d" step="复制 2D 图"; say "换图：$cur → $key"
  if [ -f "$MAPS/$key.pgm" ] && ! cmp -s "$O/site.pgm" "$MAPS/$key.pgm"; then
    local tag; tag=$(date +%Y%m%d_%H%M%S)
    mv "$MAPS/$key.pgm" "$MAPS/$key.pgm.bak_$tag"; [ -f "$MAPS/$key.yaml" ] && mv "$MAPS/$key.yaml" "$MAPS/$key.yaml.bak_$tag"
    echo "[$(ts)] ~/maps/$key.pgm 已有、内容不同 → 旧的改名 .bak_$tag"
  fi
  cp -p "$O/site.pgm" "$MAPS/$key.pgm"
  sed "s|^image:.*|image: $key.pgm|" "$O/site.yaml" > "$MAPS/$key.yaml.tmp" && mv "$MAPS/$key.yaml.tmp" "$MAPS/$key.yaml"
  grep -q "^image: $key.pgm" "$MAPS/$key.yaml" || fail "2D 图 yaml 没写对"
  was_trash=""; pgrep -f "[t]rash_picker" >/dev/null && was_trash=1
  targs=$(ps -o args= -p "$(pgrep -f 'ros2 launch fwmid_trash trash_real' | head -1)" 2>/dev/null | sed 's/.*trash_real.launch.py//')
  st step="关捡垃圾、关导航"
  bash "$TRASH_T/trash_stop.sh" 2>&1 | tail -1
  bash "$TOOLS/nav_stop.sh" 2>&1 | tail -1
  nav_gone || fail "导航没停干净：$(pgrep -af '[f]w_mid.launch.py|[b]t_navigator' | cut -c1-80 | head -2)"
  st step="改导航默认图"
  out=$(python3 "$TOOLS/fw_map_cfg.py" set "$MAPS/$key.yaml" "$O/site_3d.pcd" 2>&1) || { bash "$TOOLS/nav_start.sh" > /dev/null 2>&1 9>&-; fail "导航配置没改成（已按原来的图重开导航）：${out:0:200}"; }
  echo "[$(ts)] $out"
  st step="收起旧图的操作区 / 任务 / 上次位置"
  [ "$cur" != "$key" ] && stash_swap "$cur" "$key"
  st step="重启导航（约 1~2 分钟）"; say "用新图重开导航（约 1~2 分钟）…"
  bash "$TOOLS/nav_start.sh" 9>&- 2>&1 | tail -1
  wait_nav_ready || echo "[$(ts)] ⚠ 3 分钟没等到 Nav2 两个管理器就绪（看 ~/.ros/fwmid_nav.log）"
  local mk; mk=$(timeout 8 ros2 lifecycle get /map_server 2>/dev/null | awk '{print $1}')
  [ "${mk:-none}" != active ] && { timeout 20 ros2 lifecycle set /map_server activate > /dev/null 2>&1; echo "[$(ts)] map_server $mk → 激活"; }
  if [ -n "$was_trash" ]; then
    st step="重开捡垃圾"
    bash "$TRASH_T/trash_start.sh" ${targs:-$DEFAULT_TRASH_ARGS} 9>&- 2>&1 | tail -1
  fi
  echo "{\"key\": \"$key\", \"dir\": \"$d\", \"from\": \"$cur\", \"t\": \"$(date '+%F %T')\"}" >> "$MAPS/map_switch_log.jsonl"
  st phase=idle step="" ok=true applied="$key"
  say "导航已换成 $key。新图第一次用：在地图上点一下车现在的位置（或点「自动定位」）"
}

case "$CMD" in
  start) cmd_start ;;
  save) do_save ;;
  finish) do_save; do_stop ;;
  stop) do_stop "$ARG" ;;
  apply) do_apply "$ARG" ;;
esac
