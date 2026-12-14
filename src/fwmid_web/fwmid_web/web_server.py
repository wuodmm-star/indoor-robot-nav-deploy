#!/usr/bin/env python3
"""网页客户端的静态文件服务（ROS2 节点）：把 share/fwmid_web/www 放到 http://<本机>:port/（默认 8090，避开公司控制台 8081）。
页面通过 rosbridge（默认 ws://<本机>:9090）和 ROS2 通信。
10-17 加"一键控制"（用户："给我一页面来控制"）：白名单里的几条命令（开/关导航、开/关捡垃圾整套 只看/真抓），页面 POST /api/run 调，
GET /api/status 看谁在跑。只能跑白名单里的脚本，别的一概不接；脚本都是按进程组起停（pid 文件在 ~/.ros/）。
10-17 加 GET /api/map：地图由本节点用 TRANSIENT_LOCAL 订 /map 存着，编成 PNG 给页面（以前页面经 rosbridge 订 /map：
页面先开、导航后开时 rosbridge 建的是"只收新消息"的订阅，地图只在启动时发一次 → 永远收不到，实车用户报"网页没有地图"）；
同时给激光切片坐标系 laser_level 在 base_link 里的位置，页面把 /scan 画到地图上（对初始位置用）。
10-17 加定位可信度 + 自动定位（reloc.py）：每 2 s 算激光点有多少落在地图墙 10 cm 内；车停着、连续 10 s 红（< 35 %）就自己全图找一次，
结果唯一（第一名 ≥ 0.75 且比第二名高 ≥ 0.05）才发 /initialpose；也可以页面点"自动定位"（POST /api/run relocalize）。GET /api/loc 看状态。
10-22 加录制按钮：POST /api/rec {cmd:start|stop, note} 复用车上的 ~/calib/rec_start.sh / rec_stop.sh
（除雷达外全录 + 机械臂腕部相机 3 Hz），GET /api/rec 看是否在录 / 时长 / 已写大小 / 腕部话题进没进包。
起停都扔后台线程（rec_start 约 7 s、rec_stop 约 10 s），不占"一键控制"那唯一的工作位，也不卡 HTTP。
10-27 降负载（不再起 Python TF 监听，见 __init__；用户："关监视和推送，改成监听"）：页面不再经 rosbridge 订任何话题（原来 /rosout 全量、/scan 4 Hz、两路位姿 10 Hz、
相机 base64 5 Hz，rosbridge 自己就占 0.2~0.4 个核，还一直"Write queue full"）。改成 GET /api/live（页面可见时 2 Hz 拉）：
  · 位姿 / 速度：按请求查 TF（不订话题）；激光点：本节点本来就订的 /scan，请求时降采样
  · /plan、捡垃圾 / 机械臂状态、导航动作状态、窄门标记、覆盖路线预览：低频小消息，常驻订、只存最新
  · /rosout、相机图：按需订（8 s 内有人拉才订，没人看就退订），/rosout 在这边先按节点名过滤
  · 节点列表：本节点查（替 rosapi，rosapi 不再起）
页面 → 车（下目标 / 初始位置 / 遥控 / 捡垃圾命令 / 取消）仍走 rosbridge：只在点的时候发，不是推送。
去掉常驻 50 Hz /odom 订阅（原来只为判"车停着"）：改用 check_loc 两次 TF 位姿差。"""
import base64
import functools
import http.server
import json
import math
import os
import re
import socket
import subprocess
import threading
import time
import urllib.parse
from collections import deque

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Log
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Float64MultiArray, String
from visualization_msgs.msg import MarkerArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from fwmid_web.reloc import Reloc
from fwmid_web.sysmon import SysMon

SRC = os.path.expanduser("~/fw_mid_ws2/src")
WEB_T, TRASH_T = SRC + "/fwmid_web/tools/", SRC + "/fwmid_trash/tools/"
ACTIONS = {   # 名字 → (说明, 命令)
    "nav_start": ("开导航", "bash %snav_start.sh" % WEB_T),
    "nav_stop": ("关导航", "bash %snav_stop.sh" % WEB_T),
    "trash_look": ("开捡垃圾：只看不抓", "bash %strash_stop.sh; bash %strash_start.sh model:=m" % (TRASH_T, TRASH_T)),
    "trash_grasp": ("开捡垃圾：真抓（机械臂授权）", "bash %strash_stop.sh; bash %strash_start.sh model:=m look_only:=false arm:=true" % (TRASH_T, TRASH_T)),
    "trash_stop": ("关捡垃圾", "bash %strash_stop.sh" % TRASH_T),
}
# 页面能看的相机（按需订：8 s 内有人拉 /api/cam.jpg?topic=... 才订）；第一个是标定页默认的车头原始帧
CAM_TOPICS = ("/front_det/image/compressed", "/wrist_det/debug_image/compressed", "/front_det/debug_image/compressed")
ROSOUT_NODES = re.compile(r"door_prealign|trash_picker|grasp_attach")   # 页面日志栏只看这几个节点
PARTS = (("底盘", r"cmd_vel_to_ctrl_cmd|yhs_can"), ("定位", r"hdl_localization|lidar_localization|loc_emulator"), ("导航", r"bt_navigator"),
         ("窄门", r"door_prealign"), ("捡垃圾", r"trash_picker"))


def group_alive(pid_file):
    try:
        pg = int(open(os.path.expanduser(pid_file)).read().strip())
        os.killpg(pg, 0)
        return True
    except (OSError, ValueError):
        return False


# ------------------------------------------------- 捡垃圾操作区（2026-10-21：网页上自己画）
# 网页在地图上拖一个矩形 → POST /api/zone → 存下面这个文件 + 发 /trash_zone_cmd 给 trash_picker。
# trash_picker 自己也读这个文件，所以重启后不用再画一遍。格式 [x0, x1, y0, y1]（米，map 系）。
ZONE_FILE = os.path.expanduser("~/.ros/fwmid_trash/trash_zone.json")
ZONE_SIDE = (0.5, 60.0)      # 允许的边长（米）：比 0.5 小没意义，比 60 大基本是点错整张图


def load_zone():
    """读已保存的操作区；文件不在 / 内容不对就返回 None（= 用 picker 的启动参数默认）"""
    try:
        with open(ZONE_FILE, encoding="utf-8") as f:
            z = [float(v) for v in json.load(f)["zone"]]
        if len(z) == 4 and all(math.isfinite(v) for v in z) and z[0] < z[1] and z[2] < z[3]:
            return z
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def save_zone(zone):
    d = os.path.dirname(ZONE_FILE)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(ZONE_FILE, "w", encoding="utf-8") as f:
        json.dump(dict(zone=list(zone), updated=time.strftime("%Y-%m-%d %H:%M:%S")), f, ensure_ascii=False)


# ------------------------------------------------- 录制（2026-10-22：网页上点一下开始/停止）
# 复用 ~/calib/rec_start.sh / rec_stop.sh：除雷达外的全部话题 + 机械臂腕部相机 3 Hz。
# 这两个脚本自己会 setsid 把 ros2 bag 甩到后台，所以网页重启/刷新都不影响正在进行的录制。
REC_ROOT = os.path.expanduser("~/rec")
REC_CUR = os.path.join(REC_ROOT, ".current")
REC_LOG = os.path.join(REC_ROOT, ".web_rec.log")      # 网页这边起停脚本的输出都攒在这里
REC_TOOLS = os.path.expanduser("~/calib")
CALIB_ROOT = os.path.expanduser("~/calib/board_floor")   # 车头相机外参标定抓图：每组一个子目录
REC_NOTE_RE = re.compile(r"^[0-9A-Za-z_\-\u4e00-\u9fa5]{0,24}$")
REC_NOTE_DEFAULT = "web"
_wrist_cache = {}


def rec_session():
    """正在录的会话目录；没在录返回 None（.current 里写的是绝对路径）"""
    try:
        with open(REC_CUR, encoding="utf-8") as f:
            p = f.read().strip()
    except OSError:
        return None
    return p if p and os.path.isdir(p) else None


def rec_started_at(d):
    """会话开始时间：目录名 rec_YYYYmmdd_HHMMSS_备注 → 解析；解析不了用目录 mtime"""
    m = re.search(r"rec_(\d{8})_(\d{6})", os.path.basename(d))
    if m:
        try:
            return time.mktime(time.strptime(m.group(1) + m.group(2), "%Y%m%d%H%M%S"))
        except ValueError:
            pass
    try:
        return os.path.getmtime(d)
    except OSError:
        return time.time()


def dir_size_mb(d):
    tot = 0
    for root, _dirs, files in os.walk(d):
        for f in files:
            try:
                tot += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return tot / 1e6


def rec_bag_ready(d):
    """bag 是不是真的开录了：rec_start.sh 一开始就写 .current，但 rosbag 要等参信息抓完才建 bag/ 目录。
    网页的"正在录"以 bag/ 目录出现为准，避免提前几秒喊录。"""
    return bool(d) and os.path.isdir(os.path.join(d, "bag"))


def rec_log_tail(n=6):
    """网页起停脚本最近的输出（脚本 stdout 都重定向到 REC_LOG）"""
    try:
        with open(REC_LOG, encoding="utf-8", errors="replace") as f:
            lines = [l.rstrip() for l in f if l.strip()]
    except OSError:
        return []
    return lines[-n:]


def wrist_in_bag(d):
    """腕部相机话题有没有进包（看 bag.log 里 'Subscribed to topic' 那几行）；按会话缓存"""
    key = os.path.basename(d)
    if key in _wrist_cache:
        return _wrist_cache[key]
    n, found = 0, False
    try:
        with open(os.path.join(d, "bag.log"), encoding="utf-8", errors="replace") as f:
            for line in f:
                if "Subscribed to topic" in line:
                    n += 1
                    if "wrist_cam" in line:
                        found = True
    except OSError:
        return None
    res = dict(topics=n, wrist=found)
    _wrist_cache[key] = res
    return res


class WebServer(Node):
    def __init__(self):
        super().__init__("fwmid_web_server")
        port = int(self.declare_parameter("port", 8090).value)
        root = self.declare_parameter("root", os.path.join(get_package_share_directory("fwmid_web"), "www")).value
        self.lock = threading.Lock()
        self.job = dict(name=None, busy=False, t=None, out="")
        self.rec = dict(cmd=None, t=None, busy_until=0.0, last="", out="")   # 网页录制按钮的状态
        # 10-22 车头相机：front_det 发的原始帧（/front_det/image/compressed）→ 网页预览 + 外参标定抓图
        # 注意：**不常驻订阅**。front_det 只"有订阅者才编码"，常驻订阅会让它 24 小时以 5 Hz 编 720p
        #（实测白烧 ~10-20% 一个核）。改成"只有浏览器在取图时才订阅，8 秒没人取就退订"。
        self.cam_lock = threading.Lock()
        self.cams = {t: dict(sub=None, jpg=None, t=0.0, req=0.0) for t in CAM_TOPICS}
        self.calib = dict(busy=False, tag=None, dir=None, t0=0.0, secs=0.0, n=0, msg="")
        self.create_timer(1.0, self.cam_sub_timer)
        self.map_json, self.map_ver = None, 0
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        # 10-27 降负载：不再起 Python TF 监听（要处理全车每条 /tf，每秒几百条，web_server 空转 ~12% 一个核），
        # 车位置直接订定位输出（hdl /hdl_localization/odom 或 lidarloc /localization/pose_with_covariance，都是 map 系 base_link，10 Hz），
        # 激光切片坐标系 laser_level 是静态的：从 /tf_static 读一次
        self.poses = deque(maxlen=40)                             # (墙钟, x, y, yaw, 消息时间戳 ROS 秒)
        self.laser_tf = None
        self.create_subscription(Odometry, "/hdl_localization/odom", lambda m: self.on_pose(m.header.stamp, m.pose.pose), 10)
        self.create_subscription(PoseWithCovarianceStamped, "/localization/pose_with_covariance", lambda m: self.on_pose(m.header.stamp, m.pose.pose), 10)
        self.create_subscription(TFMessage, "/tf_static", self.on_tf_static,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        # 10-27 网页"系统负载"卡片（GET /api/sys）：每秒采样 CPU/GPU/温度/供电/前 10 进程 + 定位 TF 延迟
        def _tf_age():
            if not self.poses:
                raise RuntimeError("还没收到定位")
            return self.get_clock().now().nanoseconds * 1e-9 - self.poses[-1][4]
        self.sysmon = SysMon(tf_age_fn=_tf_age)
        self.reloc, self.scan, self.vel = None, None, (0.0, 0.0)
        self.last_pose = None                    # check_loc 上一次的 TF 位姿（判"车停着"用，替代原来 50 Hz 的 /odom 订阅）
        # 页面要看的低频小消息：常驻订、只存最新（回调就是存个引用，~1 Hz，几乎不占）
        self.live = dict(plan=None, plan_ver=0, trash=None, arm=None, cov=None, cov_ver=0, nav={}, door=[])
        rel = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, "/plan", self.on_plan, rel)
        self.create_subscription(String, "/trash/status", lambda m: self.live.__setitem__("trash", m.data), rel)
        self.create_subscription(String, "/trash/arm_status", lambda m: self.live.__setitem__("arm", m.data), rel)
        self.create_subscription(String, "/coverage/preview", self.on_cov, latched)
        self.create_subscription(MarkerArray, "/door_prealign/markers", self.on_door, rel)
        for a in ("/navigate_to_pose", "/navigate_through_poses"):
            self.create_subscription(GoalStatusArray, a + "/_action/status", lambda m, a=a: self.on_nav(a, m), rel)
        # /rosout：全车日志量大，按需订（页面在拉才订），这边先按节点名过滤再给页面
        self.rosout, self.rosout_seq, self.rosout_sub, self.live_req = deque(maxlen=80), 0, None, 0.0
        self.nodes_cache, self.nodes_t = None, 0.0
        self.health = dict(frac=None, median=None, level="未知", t=None)
        self.red_n, self.still_n, self.last_auto, self.reloc_busy = 0, 0, 0.0, False
        self.reloc_last = None
        # 尽力而为（best effort）订：激光 / 里程计发布者是传感器 QoS，按"可靠"订会对不上、一条也收不到
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.zone_pub = self.create_publisher(Float64MultiArray, "/trash_zone_cmd", 1)
        self.zone_lock = threading.Lock()        # HTTP 线程里发消息，和 rclpy 主线程互斥一下
        self.get_logger().info("捡垃圾操作区：%s（文件 %s）" % (load_zone() or "还没画过，用 picker 启动参数默认", ZONE_FILE))
        self.create_timer(2.0, self.check_loc)
        node = self

        class Handler(http.server.SimpleHTTPRequestHandler):
            def log_message(self, *a, **k):
                pass

            def send_json(self, obj, code=200):
                b = json.dumps(obj, ensure_ascii=False).encode()
                self.send_response(code); self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(b))); self.send_header("Cache-Control", "no-store"); self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                if self.path.startswith("/api/status"):
                    return self.send_json(node.status())
                if self.path.startswith("/api/sys"):
                    return self.send_json(node.sysmon.snapshot())
                if self.path.startswith("/api/map"):
                    v = self.path.split("v=")[-1] if "v=" in self.path else ""
                    if node.map_json is None:
                        return self.send_json(dict(ver=0, msg="还没收到地图（导航开了吗）", laser=node.laser()))
                    if v == str(node.map_ver):
                        return self.send_json(dict(ver=node.map_ver, same=True, laser=node.laser()))
                    return self.send_json(dict(node.map_json, laser=node.laser()))
                if self.path.startswith("/api/loc"):
                    return self.send_json(dict(health=node.health, reloc=node.reloc_last, busy=node.reloc_busy))
                if self.path.startswith("/api/zone"):
                    return self.send_json(node.zone_get())
                if self.path.startswith("/api/rec"):
                    return self.send_json(node.rec_status())
                if self.path.startswith("/api/live"):
                    return self.send_json(node.live_get(self.path))
                if self.path.startswith("/api/cam.jpg"):
                    q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
                    topic = (q.get("topic") or [CAM_TOPICS[0]])[0]
                    if topic not in node.cams:
                        return self.send_json(dict(ok=False, msg="不认识的相机话题"), 404)
                    c = node.cams[topic]
                    c["req"] = time.time()                   # 有人在看 → 触发按需订阅
                    with node.cam_lock:
                        buf = c["jpg"]
                    if buf is None:
                        return self.send_json(dict(ok=False, msg="还没收到相机画面（%s）" % topic), 503)
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(buf)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    return self.wfile.write(buf)
                if self.path.startswith("/api/cam"):
                    return self.send_json(node.cam_status())
                if self.path.startswith("/api/calib"):
                    return self.send_json(node.calib_status())
                return super().do_GET()

            def do_POST(self):
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0) or 0)) or b"{}")
                except ValueError:
                    body = {}
                if self.path.startswith("/api/zone"):
                    ok, msg = node.zone_set(body)
                    return self.send_json(dict(ok=ok, msg=msg, zone=load_zone()), 200 if ok else 400)
                if self.path.startswith("/api/rec"):
                    ok, msg = node.rec_ctl(str(body.get("cmd", "")), str(body.get("note", "")))
                    return self.send_json(dict(ok=ok, msg=msg), 200 if ok else 400)
                if self.path.startswith("/api/calib"):
                    ok, msg = node.calib_start(body.get("tag"), body.get("secs", 20))
                    return self.send_json(dict(ok=ok, msg=msg), 200 if ok else 400)
                if not self.path.startswith("/api/run"):
                    return self.send_json(dict(ok=False, msg="没有这个接口"), 404)
                if body.get("action") == "relocalize":
                    ok, msg = node.start_reloc("网页点了自动定位")
                    return self.send_json(dict(ok=ok, msg=msg), 200 if ok else 400)
                ok, msg = node.run(str(body.get("action", "")))
                self.send_json(dict(ok=ok, msg=msg), 200 if ok else 400)

        self.httpd = http.server.ThreadingHTTPServer(("0.0.0.0", port), functools.partial(Handler, directory=root))
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        try:
            ip = socket.gethostbyname(socket.gethostname())
        except Exception:  # noqa: BLE001
            ip = "<机器人IP>"
        self.get_logger().info("网页客户端：http://%s:%d/ （目录 %s；rosbridge 默认 ws://同一主机:9090；一键控制 %d 条命令）" % (ip, port, root, len(ACTIONS)))

    def on_map(self, m):
        """OccupancyGrid → RGBA PNG（上下翻转：图片第一行 = y 最大）：未知 灰半透明、占据 深、空闲 浅；和页面原来的画法一样"""
        w, h = m.info.width, m.info.height
        d = np.array(m.data, dtype=np.int16).reshape(h, w)[::-1]
        img = np.zeros((h, w, 4), np.uint8)
        img[..., :3] = np.where(d < 0, 170, np.where(d >= 65, 30, 245))[..., None]
        img[..., 3] = np.where(d < 0, 60, 255)
        ok, png = cv2.imencode(".png", img[..., [2, 1, 0, 3]])
        self.reloc = Reloc(d >= 65, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)
        self.map_ver += 1
        self.map_json = dict(ver=self.map_ver, width=w, height=h, resolution=m.info.resolution,
                             origin=[m.info.origin.position.x, m.info.origin.position.y], png=base64.b64encode(png.tobytes()).decode())
        self.get_logger().info("收到地图 %dx%d（%.2f m/格），PNG %.0f KB" % (w, h, m.info.resolution, len(png) / 1024))

    def scan_points(self):
        """最新一帧 /scan → base_link 系的点（N×2）"""
        m = self.scan
        if m is None:
            return None
        lx, ly, lyaw = self.laser()
        r = np.asarray(m.ranges, dtype=np.float64); a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > max(0.3, m.range_min)) & (r < 15.0)
        r, a = r[ok], a[ok] + lyaw
        return np.c_[lx + r * np.cos(a), ly + r * np.sin(a)] if len(r) > 50 else None

    def on_pose(self, stamp, p):
        q = p.orientation
        self.poses.append((time.time(), p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)),
                           stamp.sec + stamp.nanosec * 1e-9))

    def on_tf_static(self, m):
        for t in m.transforms:
            if t.header.frame_id == "base_link" and t.child_frame_id == "laser_level":
                q = t.transform.rotation
                self.laser_tf = [t.transform.translation.x, t.transform.translation.y, float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))]

    def robot_pose(self):
        """最新定位（map 系 base_link）；2 s 没新的就当没有定位"""
        if not self.poses or time.time() - self.poses[-1][0] > 2.0:
            raise RuntimeError("定位 2 s 没更新")
        return self.poses[-1][1:4]

    def check_loc(self):
        """每 2 s：定位可信度；车停着且连续 10 s 红 → 自动全图找一次（两次之间至少隔 2 分钟）"""
        P = self.scan_points()
        if self.reloc is None or P is None:
            return
        try:
            x, y, yaw = self.robot_pose()
        except Exception:  # noqa: BLE001
            self.health = dict(frac=None, median=None, level="没有定位（map 坐标系还没出来）", t=time.strftime("%H:%M:%S"))
            return
        lp, self.last_pose = self.last_pose, (x, y, yaw, time.time())
        if lp is not None and self.last_pose[3] - lp[3] > 0.5:
            dt = self.last_pose[3] - lp[3]
            self.vel = (math.hypot(x - lp[0], y - lp[1]) / dt, abs(math.atan2(math.sin(yaw - lp[2]), math.cos(yaw - lp[2]))) / dt)
        frac, med = self.reloc.health(x, y, yaw, P)
        level = "好" if frac >= 0.6 else "一般" if frac >= 0.35 else "差"
        self.health = dict(frac=round(frac, 2), median=round(med, 3), level=level, t=time.strftime("%H:%M:%S"), pose=[round(x, 2), round(y, 2), round(math.degrees(yaw))])
        self.red_n = self.red_n + 1 if level == "差" else 0
        still = abs(self.vel[0]) < 0.02 and abs(self.vel[1]) < 0.02
        self.still_n = self.still_n + 1 if still else 0
        # 10-27 关掉"自动重定位"：18:22:06 巡逻途中它自己触发、发了一帧 /initialpose，map→odom 一下跳了 4.26 m / 37°，
        # 之后 3 条车道全废（车其实几乎没动）。全图搜索在走廊/办公区这种重复结构里会给出"唯一但错"的解，
        # 不能无人确认就改定位。现在只提示（health.suggest_reloc），要人在网页上看过激光和墙对不上、再点「自动定位」。
        self.health["suggest_reloc"] = bool(self.red_n >= 5 and self.still_n >= 5)

    def start_reloc(self, why):
        if self.reloc is None or self.scan is None:
            return False, "还没有地图或激光（导航开了吗）"
        if self.reloc_busy:
            return False, "正在找"
        P = self.scan_points()
        if P is None:
            return False, "激光点太少"
        self.reloc_busy = True
        self.get_logger().info("自动定位开始：%s" % why)
        threading.Thread(target=self._reloc, args=(P, why), daemon=True).start()
        return True, "开始全图找位置（约 10~20 秒）"

    def _reloc(self, P, why):
        t0 = time.time()
        try:
            u = self.reloc.search(P)
            s1, x, y, yaw = u[0]; s2 = u[1][0] if len(u) > 1 else 0.0
            ok = s1 >= 0.75 and s1 - s2 >= 0.05
            res = dict(t=time.strftime("%H:%M:%S"), why=why, ok=ok, pose=[round(x, 2), round(y, 2), round(math.degrees(yaw))],
                       score=round(s1, 3), second=round(s2, 3), seconds=round(time.time() - t0, 1))
            if ok:
                m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = self.get_clock().now().to_msg()
                m.pose.pose.position.x, m.pose.pose.position.y = x, y
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                cov = [0.0] * 36; cov[0] = cov[7] = 0.25; cov[35] = 0.0685; m.pose.covariance = cov
                self.init_pub.publish(m)
                res["msg"] = "找到了，已设为初始位置"
            else:
                res["msg"] = "找不到唯一的位置（第一名 %.2f、第二名 %.2f），请手动设初始位置" % (s1, s2)
        except Exception as e:  # noqa: BLE001
            res = dict(t=time.strftime("%H:%M:%S"), why=why, ok=False, msg="出错：%r" % (e,))
        self.reloc_last = res; self.reloc_busy = False
        self.get_logger().info("自动定位：%s" % json.dumps(res, ensure_ascii=False))

    def laser(self):
        """激光切片坐标系 laser_level 在 base_link 里的位置 [x, y, yaw]；查不到用实车值 (0.28, 0, 0)"""
        return self.laser_tf or [0.28, 0.0, 0.0]

    def status(self):
        names = {n for n, _ in self.get_node_names_and_namespaces()}
        with self.lock:
            job = dict(self.job)
        return dict(
            nav=dict(running="bt_navigator" in names, by_page=group_alive("~/.ros/fwmid_nav.pid")),
            trash=dict(running="trash_picker" in names, by_script=group_alive("~/.ros/trash_real.pid")),
            job=job, actions={k: v[0] for k, v in ACTIONS.items()})

    def zone_get(self):
        names = {n for n, _ in self.get_node_names_and_namespaces()}
        return dict(ok=True, zone=load_zone(), file=ZONE_FILE, picker_running="trash_picker" in names)

    def zone_set(self, body):
        """网页画的矩形 → 校验 → 存文件 → 发 /trash_zone_cmd 给 trash_picker（在跑就立刻生效）"""
        try:
            z = [float(v) for v in body.get("zone") or []]
        except (TypeError, ValueError):
            return False, "zone 要是 4 个数 [x0, x1, y0, y1]"
        if len(z) != 4 or not all(math.isfinite(v) for v in z):
            return False, "zone 要是 4 个有限数 [x0, x1, y0, y1]"
        x0, x1, y0, y1 = z
        if x1 <= x0 or y1 <= y0:
            return False, "右下角要在左上角的右下方（要 x1 > x0、y1 > y0）"
        dx, dy = x1 - x0, y1 - y0
        if not (ZONE_SIDE[0] <= dx <= ZONE_SIDE[1] and ZONE_SIDE[0] <= dy <= ZONE_SIDE[1]):
            return False, "边长要 %.1f~%.0f 米（现在画的是 %.2f × %.2f 米）" % (ZONE_SIDE[0], ZONE_SIDE[1], dx, dy)
        save_zone([x0, x1, y0, y1])
        m = Float64MultiArray()
        m.data = [x0, x1, y0, y1]
        with self.zone_lock:
            self.zone_pub.publish(m)
        msg = "操作区已保存并下发：x %.2f~%.2f、y %.2f~%.2f（%.2f × %.2f 米）" % (x0, x1, y0, y1, dx, dy)
        self.get_logger().info("网页画操作区 → %s" % msg)
        return True, msg

    def on_cam(self, topic, m):
        """相机最新一帧（发布方已按 JPEG 编好，直接存字节，不再重编码）"""
        with self.cam_lock:
            self.cams[topic]["jpg"], self.cams[topic]["t"] = bytes(m.data), time.time()

    def cam_sub_timer(self):
        """按需订阅（每秒查一次）：8 秒内有人拉过这个相机才订，没人看就退订（发布方"有订阅才编码"，不看不费）；
        /rosout 同理：8 秒内有人拉 /api/live 才订"""
        now = time.time()
        for topic, c in self.cams.items():
            want = now - c["req"] < 8.0
            if want and c["sub"] is None:
                c["sub"] = self.create_subscription(CompressedImage, topic, lambda m, t=topic: self.on_cam(t, m), qos_profile_sensor_data)
                self.get_logger().info("网页看相机：已订阅 %s" % topic)
            elif not want and c["sub"] is not None:
                self.destroy_subscription(c["sub"]); c["sub"] = None
                with self.cam_lock:
                    c["jpg"], c["t"] = None, 0.0
                self.get_logger().info("网页不再看相机：已退订 %s" % topic)
        want = now - self.live_req < 8.0
        if want and self.rosout_sub is None:
            self.rosout_sub = self.create_subscription(Log, "/rosout", self.on_rosout, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        elif not want and self.rosout_sub is not None:
            self.destroy_subscription(self.rosout_sub); self.rosout_sub = None

    def cam_status(self):
        c = self.cams[CAM_TOPICS[0]]
        with self.cam_lock:
            has, age = c["jpg"] is not None, (time.time() - c["t"]) if c["jpg"] else -1
            kb = round(len(c["jpg"]) / 1024.0, 1) if c["jpg"] else 0
        return dict(has=has, age_s=round(age, 2), size_kb=kb)

    # ---------- 10-27 /api/live：页面要看的一切（替 rosbridge 推送） ----------
    def on_plan(self, m):
        P = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
        k = max(1, len(P) // 300)                                # 最多 300 点
        self.live["plan"] = [[round(x, 2), round(y, 2)] for x, y in P[::k]]; self.live["plan_ver"] += 1

    def on_cov(self, m):
        self.live["cov"] = m.data; self.live["cov_ver"] += 1

    def on_door(self, m):
        q2y = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.live["door"] = [dict(type=k.type, x=round(k.pose.position.x, 3), y=round(k.pose.position.y, 3), yaw=round(q2y(k.pose.orientation), 3), text=k.text)
                             for k in m.markers if k.action == 0]

    def on_nav(self, a, m):
        if m.status_list:
            self.live["nav"][a] = int(m.status_list[-1].status)

    def on_rosout(self, m):
        if ROSOUT_NODES.search(m.name):
            self.rosout_seq += 1
            self.rosout.append((self.rosout_seq, m.name, int(m.level), m.msg[:300]))

    def nodes(self):
        if self.nodes_cache is None or time.time() - self.nodes_t > 4.0:
            names = [n for n, _ in self.get_node_names_and_namespaces()]
            parts = [[k, any(re.search(rx, n) for n in names)] for k, rx in PARTS]
            door_new = self.count_subscribers("/door_prealign/cancel") > 0 if parts[3][1] else None
            self.nodes_cache, self.nodes_t = dict(parts=parts, trash=parts[4][1], door_new=door_new), time.time()
        return self.nodes_cache

    def live_get(self, path):
        """?since=<日志序号>&scan=1&plan_v=..&cov_v=..：只给页面没有的（路线 / 覆盖预览按版本号，日志按序号）"""
        self.live_req = time.time()
        q = urllib.parse.parse_qs(urllib.parse.urlparse(path).query)
        g = lambda k, d: (q.get(k) or [d])[0]
        out = dict(t=round(time.time(), 2), nodes=self.nodes(), nav=self.live["nav"], door=self.live["door"],
                   trash=self.live["trash"], arm=self.live["arm"], plan_ver=self.live["plan_ver"], cov_ver=self.live["cov_ver"])
        try:
            x, y, yaw = self.robot_pose()
            out["pose"] = [round(x, 3), round(y, 3), round(yaw, 4)]
            old = next((e for e in reversed(self.poses) if self.poses[-1][4] - e[4] >= 0.5), None)   # 0.5 s 前那一帧
            if old is not None:
                dt = self.poses[-1][4] - old[4]
                out["speed"] = [round(math.hypot(x - old[1], y - old[2]) / dt, 2), round(math.atan2(math.sin(yaw - old[3]), math.cos(yaw - old[3])) / dt, 3)]
        except Exception:  # noqa: BLE001  定位还没出来 / TF 缓存不够 0.5 s
            pass
        if g("plan_v", "") != str(self.live["plan_ver"]):
            out["plan"] = self.live["plan"] or []
        if g("cov_v", "") != str(self.live["cov_ver"]):
            out["cov"] = self.live["cov"]
        if g("scan", "0") == "1" and self.scan is not None:      # laser_level 系的点，隔一个取一个（和原来页面一样）
            m = self.scan; r = np.asarray(m.ranges, dtype=np.float64)[::2]; a = m.angle_min + np.arange(len(r)) * 2 * m.angle_increment
            ok = np.isfinite(r) & (r >= m.range_min) & (r <= min(m.range_max, 30.0))
            out["scan"] = np.round(np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 2).tolist()
        since = int(g("since", "0") or 0)
        out["rosout"] = [list(e) for e in self.rosout if e[0] > since]
        out["rosout_seq"] = self.rosout_seq
        return out

    def calib_status(self):
        with self.lock:
            c = dict(self.calib)
        left = max(0.0, c["secs"] - (time.time() - c["t0"])) if c["busy"] else 0.0
        sets = []
        try:
            for name in sorted(os.listdir(CALIB_ROOT)):
                d = os.path.join(CALIB_ROOT, name)
                if os.path.isdir(d):
                    sets.append(dict(tag=name, n=sum(1 for f in os.listdir(d) if f.endswith(".jpg"))))
        except OSError:
            pass
        return dict(busy=c["busy"], tag=c["tag"], dir=c["dir"], n=c["n"], left=round(left, 1),
                    msg=c["msg"], sets=sets, cam=self.cam_status())

    def calib_start(self, tag, secs):
        tag = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fa5]", "", str(tag or "").strip())[:24] or "g"
        try:
            secs = max(4.0, min(60.0, float(secs)))
        except (TypeError, ValueError):
            secs = 20.0
        with self.lock:
            if self.calib["busy"]:
                return False, "上一组还在拍（%s）" % self.calib["tag"]
        with self.cam_lock:
            if self.cam_jpg is None:
                return False, "还没收到车头相机画面（front_det 在跑吗？）"
        d = os.path.join(CALIB_ROOT, tag)
        os.makedirs(d, exist_ok=True)
        for f in os.listdir(d):           # 同名组重拍就清掉旧的（只清这一组，不动别的组）
            if f.endswith(".jpg") or f == "meta.json":
                os.remove(os.path.join(d, f))
        with self.lock:
            self.calib.update(busy=True, tag=tag, dir=d, t0=time.time(), secs=secs, n=0, msg="")
        self.cam_last_req = time.time()          # 抓图期间保持订阅
        threading.Thread(target=self._calib_run, args=(tag, secs, d), daemon=True).start()
        return True, "开始拍 %s，%.0f 秒（请把棋盘摆稳、不要动）" % (tag, secs)

    def _calib_run(self, tag, secs, d):
        """按固定间隔把"最新一帧"落盘（约 3 张/秒），结束写 meta.json"""
        n, t0, last = 0, time.time(), 0.0
        while time.time() - t0 < secs:
            self.cam_last_req = time.time()      # 抓图期间别退订
            if time.time() - last >= 0.33:
                with self.cam_lock:
                    buf, ts = self.cam_jpg, self.cam_t
                if buf is not None and time.time() - ts < 1.0:      # 画面得是新的
                    with open(os.path.join(d, "b%03d.jpg" % n), "wb") as fh:
                        fh.write(buf)
                    n += 1
                    with self.lock:
                        self.calib["n"] = n
                last = time.time()
            time.sleep(0.05)
        with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as fh:
            json.dump(dict(tag=tag, secs=secs, frames=n, at=time.strftime("%F %T")), fh, ensure_ascii=False, indent=1)
        with self.lock:
            self.calib.update(busy=False, msg="拍完 %s：%d 张 → %s" % (tag, n, d))
        self.get_logger().info("网页标定抓图：%s %d 张 → %s" % (tag, n, d))

    # ------------------------------------------------ 录制（网页按钮）
    def rec_status(self):
        d = rec_session()
        started = rec_bag_ready(d)          # bag/ 出现才算真的在录
        with self.lock:
            cmd, t = self.rec["cmd"], self.rec["t"]
            cap = self.rec["busy_until"]
            last = self.rec["last"]
        # busy 不看固定时长，看"文件状态有没有到目标"：
        #   start：bag/ 还没出现 = 还在启动；stop：.current 还在 = 还在收尾。
        #   busy_until 只当保险丝（脚本万一卡死，最多忙 25/40 秒就放开按钮）。
        busy = time.time() < cap and ((cmd == "start" and not started) or (cmd == "stop" and d is not None))
        tail = rec_log_tail(20)
        if not last and tail:
            last = tail[-1]
        if not started and tail:
            # 停完之后给一句像人话的总结：包多大、录多久、腕部进了多少条
            pick = [ln.strip() for ln in tail
                    if ("Bag size" in ln) or ("Duration" in ln) or ("wrist_cam/color/compressed" in ln)]
            if pick:
                last = " · ".join(pick[:3])
        st = dict(recording=started, started_dir=d is not None, busy=busy, cmd=cmd, t=t, last=last,
                  out=tail[-4:] if tail else [])
        try:
            sv = os.statvfs(REC_ROOT)
            st["disk_free_gb"] = round(sv.f_bavail * sv.f_frsize / 1e9, 1)
        except OSError:
            st["disk_free_gb"] = None
        if d:
            st.update(dir=d, name=os.path.basename(d),
                      seconds=int(max(0, time.time() - rec_started_at(d))),
                      size_mb=round(dir_size_mb(d), 1), bag=wrist_in_bag(d))
        return st

    def rec_ctl(self, cmd, note=""):
        """网页点开始/停止：只做参数校验 + 把脚本甩到后台（setsid），立刻返回。
        rec_start.sh 要先抓一遍参数、再等 bag 订阅上话题；同步等它会把 HTTP 卡 40 秒，
        所以状态一律从文件（~/rec/.current、脚本日志）读，不靠"等子进程退出"。"""
        if cmd not in ("start", "stop"):
            return False, "cmd 只能是 start / stop"
        d = rec_session()
        with self.lock:
            # 同一个"卡住的忙"判定：按文件状态 + 保险丝
            if time.time() < self.rec["busy_until"] and (
                    (self.rec["cmd"] == "start" and not rec_bag_ready(d)) or (self.rec["cmd"] == "stop" and d is not None)):
                return False, "上一条录制命令（%s）还在进行" % self.rec["cmd"]
        if cmd == "start":
            if d and rec_bag_ready(d):
                return False, "已经在录了：%s" % os.path.basename(d)
            if d:
                return False, "上一次启动还没完成（bag 还没开始录），等几秒再点"
            note = (note or "").strip() or REC_NOTE_DEFAULT
            if not REC_NOTE_RE.match(note):
                return False, "备注只能用中文/字母/数字/下划线/短横，最多 24 个字"
            ok, msg = self._rec_spawn("start", note), "开始录制…（约 15 秒后状态变成『正在录』）"
        else:
            if not d:
                return False, "现在没在录"
            ok, msg = self._rec_spawn("stop", ""), "正在停止并出汇总…（约 15 秒）"
        if not ok:
            return False, "启动脚本失败，看 ~/rec/.web_rec.log"
        with self.lock:
            self.rec.update(cmd=cmd, t=time.strftime("%H:%M:%S"),
                            busy_until=time.time() + (25 if cmd == "start" else 40))
        return True, msg

    def _rec_spawn(self, cmd, note):
        """把 rec_start.sh / rec_stop.sh 甩到独立会话里跑：网页刷新、web 服务重启都不影响录制"""
        script = os.path.join(REC_TOOLS, "rec_start.sh" if cmd == "start" else "rec_stop.sh")
        argv = ["bash", script] + ([note] if cmd == "start" else [])
        try:
            os.makedirs(REC_ROOT, exist_ok=True)
            with open(REC_LOG, "a", encoding="utf-8") as fh:
                fh.write("\n=== %s  网页点 %s %s ===\n" % (time.strftime("%F %T"), cmd, note or ""))
                fh.flush()
                subprocess.Popen(["setsid"] + argv, stdout=fh, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True, close_fds=True)
        except Exception as e:  # noqa: BLE001
            with self.lock:
                self.rec["last"] = "启动失败：%r" % (e,)
            return False
        self.get_logger().info("网页录制：已后台启动 %s %s" % (cmd, note))
        return True

    def run(self, name):
        if name not in ACTIONS:
            return False, "不认识的命令"
        names = {n for n, _ in self.get_node_names_and_namespaces()}
        if name == "nav_start" and "bt_navigator" in names:
            return False, "导航已经在跑（可能是终端里开的），不重复开"
        if name == "nav_stop" and not group_alive("~/.ros/fwmid_nav.pid"):
            return False, "导航不是网页开的：请在开它的终端里按 Ctrl+C"
        with self.lock:
            if self.job["busy"]:
                return False, "上一条命令（%s）还在执行" % ACTIONS[self.job["name"]][0]
            self.job = dict(name=name, busy=True, t=time.strftime("%H:%M:%S"), out="")
        self.get_logger().info("网页一键控制：%s" % ACTIONS[name][0])
        threading.Thread(target=self._exec, args=(name,), daemon=True).start()
        return True, "已开始：%s" % ACTIONS[name][0]

    def _exec(self, name):
        try:
            r = subprocess.run(["bash", "-c", ACTIONS[name][1]], capture_output=True, text=True, timeout=120)
            out = (r.stdout + r.stderr).strip()
        except subprocess.TimeoutExpired:
            out = "超时（120 s）"
        lines = [l.split("]: ")[-1] for l in out.splitlines() if l.strip()][-6:]
        with self.lock:
            self.job.update(busy=False, out="\n".join(lines))
        self.get_logger().info("网页一键控制完成：%s → %s" % (ACTIONS[name][0], " / ".join(lines)[:200]))


def main():
    rclpy.init(); n = WebServer()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.httpd.shutdown(); rclpy.try_shutdown()


if __name__ == "__main__":
    import rclpy.executors
    main()
