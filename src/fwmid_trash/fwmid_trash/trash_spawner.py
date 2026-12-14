#!/usr/bin/env python3
"""仿真：在巡逻区随机放垃圾（离墙 ≥ 0.4 m、彼此 ≥ 0.8 m），发真值 /sim/trash_truth（JSON，只给评估用，识别/抓取不看它）。
三类（对应公司三分类放置 place0/1 可回收、place2/3 不可回收、place4/5 有害）：
  bottle 蓝瓶（可回收）  can 黄罐（可回收）  cup 绿杯（不可回收）  paper 紫纸团（不可回收）  battery 红电池（有害）"""
import json
import math
import random

import numpy as np
import rclpy
import yaml
from gazebo_msgs.srv import SpawnEntity
from PIL import Image
from rclpy.node import Node
from std_msgs.msg import String

KINDS = {  # 形状, 尺寸, 颜色(rgba), 质量
    "bottle": ("cylinder", (0.032, 0.18), (0.05, 0.25, 0.95, 1), 0.04),
    "can": ("cylinder", (0.033, 0.12), (0.95, 0.85, 0.05, 1), 0.03),
    "cup": ("cylinder", (0.040, 0.09), (0.10, 0.80, 0.15, 1), 0.02),
    "paper": ("sphere", (0.045,), (0.85, 0.10, 0.80, 1), 0.01),
    "battery": ("box", (0.07, 0.028, 0.028), (0.90, 0.05, 0.05, 1), 0.05),
}


def sdf(name, kind, lying_yaw):
    shape, dims, c, m = KINDS[kind]
    if shape == "cylinder":
        geo = "<cylinder><radius>%f</radius><length>%f</length></cylinder>" % dims
        z, pose = dims[1] / 2, "0 0 0 0 0 0"
        if kind == "bottle":                        # 瓶子躺着（长条，抓取要看朝向）
            z, pose = dims[0], "0 0 0 0 1.5708 0"
    elif shape == "sphere":
        geo = "<sphere><radius>%f</radius></sphere>" % dims; z, pose = dims[0], "0 0 0 0 0 0"
    else:
        geo = "<box><size>%f %f %f</size></box>" % dims; z, pose = dims[2] / 2, "0 0 0 0 0 0"
    col = "%f %f %f %f" % c
    # velocity_decay：Gazebo 里没有滚动阻力，球/横躺的瓶子一点扰动就一直滚（10-16 实测纸团滚走 → 抓空）
    return """<?xml version="1.0"?><sdf version="1.6"><model name="%s"><link name="link">
<velocity_decay><linear>0.8</linear><angular>0.9</angular></velocity_decay>
<inertial><mass>%f</mass><inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz></inertia></inertial>
<collision name="c"><pose>%s</pose><geometry>%s</geometry><surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>
<visual name="v"><pose>%s</pose><geometry>%s</geometry><material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>
</link></model></sdf>""" % (name, m, pose, geo, pose, geo, col, col), z


class Spawner(Node):
    def __init__(self):
        super().__init__("trash_spawner")
        p = lambda k, d: self.declare_parameter(k, d).value
        zone = [float(v) for v in p("zone", [-6.0, 0.0, -2.8, -1.0])]
        n = int(p("count", 6)); seed = int(p("seed", 0))
        kinds = list(p("kinds", ["bottle", "can", "cup", "paper", "battery", "battery"]))
        rng = random.Random(seed)
        mp = p("map_yaml", "")
        m = yaml.safe_load(open(mp))
        img = np.array(Image.open(m["image"] if m["image"].startswith("/") else mp.rsplit("/", 1)[0] + "/" + m["image"]).convert("L"))
        res, (ox, oy) = m["resolution"], m["origin"][:2]; H = img.shape[0]
        occ = np.argwhere(img < 100); occ_xy = np.c_[ox + (occ[:, 1] + 0.5) * res, oy + (H - 1 - occ[:, 0] + 0.5) * res]
        self.items = []
        for k in range(n):
            for _ in range(500):
                x, y = rng.uniform(zone[0] + 0.3, zone[1] - 0.3), rng.uniform(zone[2] + 0.3, zone[3] - 0.3)
                if np.min(np.hypot(occ_xy[:, 0] - x, occ_xy[:, 1] - y)) < 0.4:
                    continue
                if any(math.hypot(x - it["x"], y - it["y"]) < 0.8 for it in self.items):
                    continue
                break
            kind = kinds[k % len(kinds)]
            self.items.append(dict(name="trash_%d_%s" % (k, kind), kind=kind, x=round(x, 3), y=round(y, 3), yaw=round(rng.uniform(-math.pi, math.pi), 3)))
        self.cli = self.create_client(SpawnEntity, "/spawn_entity")
        self.pub = self.create_publisher(String, "/sim/trash_truth", rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self.go)
        self.done = False

    def go(self):
        if self.done or not self.cli.wait_for_service(timeout_sec=0.5):
            return
        self.done = True
        for it in self.items:
            xml, z = sdf(it["name"], it["kind"], it["yaw"])
            r = SpawnEntity.Request(); r.name, r.xml = it["name"], xml
            r.initial_pose.position.x, r.initial_pose.position.y, r.initial_pose.position.z = it["x"], it["y"], z + 0.005
            r.initial_pose.orientation.z, r.initial_pose.orientation.w = math.sin(it["yaw"] / 2), math.cos(it["yaw"] / 2)
            self.cli.call_async(r)
        self.pub.publish(String(data=json.dumps(self.items, ensure_ascii=False)))
        self.get_logger().info("放了 %d 个垃圾：%s" % (len(self.items), ", ".join("%s(%.1f,%.1f)" % (i["kind"], i["x"], i["y"]) for i in self.items)))


def main():
    rclpy.init(); n = Spawner()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    import rclpy.executors
    main()
