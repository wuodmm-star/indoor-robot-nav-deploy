#!/usr/bin/env python3
"""仿真识别（替代真车 DINO + SAM3 识别服务）：RGB-D → 按颜色分割垃圾 → 深度算三维点 → 主成分分析算长条方向 →
vision_msgs/Detection3DArray（相机光学系；class_id = 物体名，bbox 方向 = 长轴）。
噪声：漏检 p_drop、位置高斯 sigma_pos、偶尔认错 p_confuse（往另一类错）。另发 ~/debug_image（框 + 标签，网页/调试用）。"""
import math
import random

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

# OpenCV HSV（H 0~180）
COLORS = {
    "bottle": [((100, 120, 50), (130, 255, 255))],
    "can": [((20, 120, 80), (35, 255, 255))],
    "cup": [((45, 100, 50), (80, 255, 255))],
    "paper": [((140, 100, 50), (165, 255, 255))],
    "battery": [((0, 120, 60), (8, 255, 255)), ((172, 120, 60), (180, 255, 255))],
}


class SimDetector(Node):
    def __init__(self):
        super().__init__("sim_detector")
        p = lambda k, d: self.declare_parameter(k, d).value
        cam = p("camera", "/front_cam/front_cam")
        self.min_area = int(p("min_area", 25))
        self.p_drop = float(p("p_drop", 0.10))
        self.sigma = float(p("sigma_pos", 0.01))
        self.p_conf = float(p("p_confuse", 0.02))
        self.max_range = float(p("max_range", 3.0))
        self.rng = random.Random(int(p("seed", 3)))
        self.br = CvBridge()
        self.K = None
        self.create_subscription(CameraInfo, cam + "/camera_info", self.on_info, 5)
        rgb = message_filters.Subscriber(self, Image, cam + "/image_raw")
        dep = message_filters.Subscriber(self, Image, cam + "/depth/image_raw")
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, dep], 5, 0.05)
        self.sync.registerCallback(self.on_pair)
        self.pub = self.create_publisher(Detection3DArray, "~/detections", 10)
        self.dbg = self.create_publisher(Image, "~/debug_image", 2)
        self.dbg_jpg = self.create_publisher(CompressedImage, "~/debug_image/compressed", 2)   # 网页客户端看识别画面（JPEG，≤ 2 Hz）
        self.last_jpg = 0.0

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def on_pair(self, rgb_msg, dep_msg):
        if self.K is None:
            return
        bgr = self.br.imgmsg_to_cv2(rgb_msg, "bgr8")
        depth = self.br.imgmsg_to_cv2(dep_msg, "32FC1")
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        out = Detection3DArray(); out.header = rgb_msg.header
        names = list(COLORS)
        for name, ranges in COLORS.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
            n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
            for k in range(1, n):
                if stats[k, cv2.CC_STAT_AREA] < self.min_area or self.rng.random() < self.p_drop:
                    continue
                blob = (lab == k).astype(np.uint8)
                er = cv2.erode(blob, np.ones((3, 3), np.uint8))       # 去掉轮廓边缘（边缘像素的深度常打到后面的墙）
                if er.sum() >= 6:
                    blob = er
                vv, uu = np.nonzero(blob)
                z = depth[vv, uu]
                ok = np.isfinite(z) & (z > 0.05) & (z < self.max_range)
                if ok.sum() < 6:
                    continue
                vv, uu, z = vv[ok], uu[ok], z[ok]
                z30 = np.percentile(z, 30)                             # 物体在背景前面：只用离相机近的那部分
                near = (z >= z30 - 0.05) & (z <= z30 + 0.10)
                vv, uu, z = vv[near], uu[near], z[near]
                if len(z) < 6:
                    continue
                P = np.c_[(uu - cx) * z / fx, (vv - cy) * z / fy, z]
                c = np.median(P, axis=0) + np.array([self.rng.gauss(0, self.sigma) for _ in range(3)])
                ev, evec = np.linalg.eigh(np.cov((P - P.mean(0)).T))
                ax = evec[:, -1]                                   # 长轴（相机系）
                elong = math.sqrt(max(ev[-1], 1e-9) / max(ev[-2], 1e-9))
                label = name
                if self.rng.random() < self.p_conf:
                    label = self.rng.choice([x for x in names if x != name])
                d = Detection3D(); d.header = rgb_msg.header
                h = ObjectHypothesisWithPose(); h.hypothesis.class_id = label; h.hypothesis.score = float(min(1.0, ok.sum() / 400.0))
                d.results.append(h)
                d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = map(float, c)
                # 方向：把 x 轴转到长轴的四元数
                xa = np.array([1.0, 0, 0]); v = np.cross(xa, ax); s = np.linalg.norm(v); cth = float(np.dot(xa, ax))
                if s < 1e-6:
                    qx = qy = qz = 0.0; qw = 1.0
                else:
                    th = math.atan2(s, cth); v = v / s
                    qx, qy, qz, qw = v[0] * math.sin(th / 2), v[1] * math.sin(th / 2), v[2] * math.sin(th / 2), math.cos(th / 2)
                d.bbox.center.orientation.x, d.bbox.center.orientation.y, d.bbox.center.orientation.z, d.bbox.center.orientation.w = qx, qy, qz, qw
                d.bbox.size.x, d.bbox.size.y, d.bbox.size.z = float(np.ptp(P[:, 0])), float(np.ptp(P[:, 1])), float(elong)
                out.detections.append(d)
                x0, y0, w, hh = stats[k, :4]
                cv2.rectangle(bgr, (x0, y0), (x0 + w, y0 + hh), (0, 255, 255), 1)
                cv2.putText(bgr, "%s %.2fm" % (label, c[2]), (x0, max(10, y0 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
        self.pub.publish(out)
        if self.dbg.get_subscription_count():
            m = self.br.cv2_to_imgmsg(bgr, "bgr8"); m.header = rgb_msg.header; self.dbg.publish(m)
        import time as _t
        if self.dbg_jpg.get_subscription_count() and _t.time() - self.last_jpg > 0.5:
            self.last_jpg = _t.time()
            ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                c = CompressedImage(); c.header = rgb_msg.header; c.format = "jpeg"; c.data = buf.tobytes(); self.dbg_jpg.publish(c)


def main():
    rclpy.init(); n = SimDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    import rclpy.executors
    main()
