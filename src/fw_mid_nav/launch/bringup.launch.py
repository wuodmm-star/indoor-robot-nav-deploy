# FW-mid 基础链路：CAN 底盘 + RoboSense 雷达 + FAST-LIO 里程计 + 静态 TF + 速度适配 + 点云过滤。
#
# TF 树（职责唯一）：
#   map ──(hdl 3D 定位，localization.launch.py)──> odom
#   odom ──(静态，雷达在车上的位置)──> camera_init ──(FAST-LIO)──> body ──(静态，反过来)──> base_link
#   base_link ──(静态，带实测倾角)──> laser_link（雷达点云坐标系）
#   base_link ──(静态，水平)──> laser_level（二维 /scan 切片用）
# 这条 odom→camera_init→body→base_link 的写法与 10-10 建 3D 图时相同，所以能直接用那张 3D 图。
# 轮速里程计只发 /odom 话题（给 Nav2 读当前速度），不发 TF。
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    pkg = get_package_share_directory("fw_mid_nav")
    tf = lambda name, xyz, ypr, parent, child: Node(
        package="tf2_ros", executable="static_transform_publisher", name=name,
        arguments=["--x", xyz[0], "--y", xyz[1], "--z", xyz[2], "--yaw", ypr[0], "--pitch", ypr[1], "--roll", ypr[2],
                   "--frame-id", parent, "--child-frame-id", child])
    # 10-28 机械臂自身过滤（用户："先设初始位置，然后做适配节点并行跑，自身过滤"）：
    #   arm_tree（臂关节 + TF）→ self_filter：/rslidar_points_init 去掉臂和夹着的垃圾 → /rslidar_points_self → cloud_filter（避障）。
    #   robot_self_filter 在 ~/ext_ws（start_all.sh 会 source）；找不到就不起，cloud_filter 0.5 s 收不到 self 会自动改吃原始点云。
    #   实测：臂入镜时去掉 99% 的臂上点，CPU ~7%，多 ~10 ms 延迟。回退：self_filter:=false
    sf_launch = os.path.expanduser("~/ext_ws/fw_config/self_filter_fw.launch.py")
    try:
        get_package_prefix("robot_self_filter")
        sf_ok = os.path.exists(sf_launch)
    except PackageNotFoundError:
        sf_ok = False
    sf_on = IfCondition(LaunchConfiguration("self_filter"))
    arm_self = [DeclareLaunchArgument("self_filter", default_value="true"), DeclareLaunchArgument("arm_home_trigger", default_value="true")]
    if sf_ok:
        arm_self += [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("fw_mid_arm_description"), "launch", "arm_tree.launch.py")), condition=sf_on),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(sf_launch), condition=sf_on),
            # 10-28 用户："做一个触发器，捡到垃圾归位时清理局部规划的代价地图"——臂回收臂位 / 巡航看地位并停稳就清局部代价地图
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("fwmid_arm_home_trigger"), "launch", "arm_home_trigger.launch.py")),
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration("self_filter"), "' == 'true' and '", LaunchConfiguration("arm_home_trigger"), "' == 'true'"]))),
        ]
    else:
        arm_self.append(LogInfo(msg="⚠ 找不到 robot_self_filter（没 source ~/ext_ws？）或 " + sf_launch + "：不起臂自身过滤，避障用原始点云"))
    return LaunchDescription(arm_self + [
        DeclareLaunchArgument("gear", default_value="6"),
        # 建图时才打开（mapping.launch.py 传入）：FAST-LIO 存图开关 + 存图路径（调用 /map_save 服务时写出 PCD，坐标系 camera_init）
        DeclareLaunchArgument("save_map", default_value="false"),
        DeclareLaunchArgument("map_save_path", default_value=""),
        # 1. 底盘 CAN 驱动（can0 由开机服务 fw-mid-can0.service 自动设 500k 并打开，不用手动开）
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("yhs_can_control"), "launch", "yhs_can_control.launch.py")),
            launch_arguments={"can_interface": "can_chassis", "read_only": LaunchConfiguration("read_only", default="false")}.items()),  # 59 车：底盘 PCAN 口叫 can_chassis
        # 2. RoboSense Fairy 雷达驱动：/rslidar_points_init（XYZIRT）+ /rslidar_imu_init（内置 IMU）
        Node(package="rslidar_sdk", executable="rslidar_sdk_node", name="rslidar_sdk_node", output="screen",
             parameters=[{"config_path": os.path.join(pkg, "config", "rslidar.yaml")}]),
        # 3. FAST-LIO 激光惯性里程计：发 camera_init→body TF、/Odometry、/cloud_registered_body
        Node(package="fast_lio_robosense", executable="fastlio_mapping", name="laserMapping", output="screen",
             parameters=[os.path.join(pkg, "config", "fast_lio_fairy.yaml"),
                         {"pcd_save.pcd_save_en": ParameterValue(arg("save_map"), value_type=bool),
                          "map_file_path": ParameterValue(arg("map_save_path"), value_type=str)}]),
        # 4. 静态 TF（雷达中心在 base_link 前 0.28 m、上 0.355 m；倾角为 2026-10-10 地面拟合 roll -0.65° / pitch -0.92°）
        tf("odom_to_lio", ("0.28", "0", "0.355"), ("0", "0", "0"), "odom", "camera_init"),
        tf("lio_body_to_base", ("-0.28", "0", "-0.355"), ("0", "0", "0"), "body", "base_link"),
        tf("base_link_to_laser", ("0.28", "0", "0.355"), ("0", "-0.01606", "-0.01134"), "base_link", "laser_link"),
        tf("base_link_to_laser_level", ("0.28", "0", "0.355"), ("0", "0", "0"), "base_link", "laser_level"),
        # 5. /cmd_vel → 底盘 /ctrl_cmd（rad/s → deg/s；0.8 s 保持 + 0.8 s 看门狗）
        Node(package="fw_mid_bringup", executable="cmd_vel_to_ctrl_cmd_node", name="cmd_vel_to_ctrl_cmd", output="screen",   # 10-27 C++ 版（逻辑同 .py，隔离域 A/B 一致）
             # 10-29 publish_rate 20 → 50 Hz（11-06 改 40 Hz，见下）：底盘手册 V2.3.3 要求 ctrl_cmd 周期 10~50 ms（例程 10 ms；ROS2 驱动手册要求 ≥ 50 Hz）。
             # 20 Hz 正卡在 50 ms 上限，10-27 bag 实测间隔最大 210 ms；50 Hz = 20 ms，抖一拍仍在规格内。
             parameters=[{"gear": arg("gear"), "minimum_active_duration": 0.8, "cmd_timeout": 0.8, "publish_rate": 40.0,   # 11-06 用户"控制发布频率匹配"：导航 20 Hz × 2 = 40 Hz，每条导航指令正好发 2 遍；25 ms 仍在手册 10~50 ms 内
                          # 全向（横移）模式：到待行位后用 crab 档(8)横向居中
                          # 2026-11-01 用户启用横移：仅纯横向指令切蟹行档；零速仍用常规档。硬件横移待实测。
                          "enable_lateral": True, "crab_gear": 8, "enable_station_diagonal": True}]),
        # 6. 轮速里程计：只发 /odom 话题（线速度 ×0.963 实测校正），TF 由 FAST-LIO 负责
        Node(package="fw_mid_bringup", executable="ctrl_fb_to_odom_node", name="ctrl_fb_to_odom", output="screen",   # 10-27 C++ 版（Python 版 0.21 核 → 0.05）
             parameters=[{"publish_tf": False, "linear_scale": 0.963, "angular_scale": 1.0}]),
        # 7. 车体外形（rviz 显示用）
        Node(package="fw_mid_bringup", executable="robot_marker.py", name="robot_marker", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz", default="true")),   # 10-27：只给车上 rviz 画车框，rviz:=false 时不起
             parameters=[{"length": 0.73, "width": 0.50, "height": 0.34}]),   # 10-27 车身 0.73 x 0.50
        # 8. 点云过滤：去车身(CropBox，base_link) → 按 TF 在 base_link 截高度 0~1.4 m → 3 cm 降采样 → 孤立点删除(0.10 m 内无邻点) → 车身 1 m 内更严(0.15 m 内不足 10 点删)
        #    /rslidar_points_filtered（去车身）给避障层"清除"用；/rslidar_points_scan（再去孤立点）给避障层"标记"和 /scan 用
        Node(package="fw_mid_bringup", executable="cloud_filter_node", name="cloud_filter", output="screen",
             # 10-28：输入改成臂自身过滤后的点云；超过 0.5 s 没来（self_filter 挂了 / 没起）就改吃原始点云并告警
            parameters=[{"input_topic": "/rslidar_points_self", "fallback_topic": "/rslidar_points_init", "fallback_timeout_s": 0.5,
                          "crop_frame": "base_link",
                          "crop_min_x": -0.55, "crop_max_x": 0.35, "crop_min_y": -0.50, "crop_max_y": 0.50,
                          "crop_min_z": -0.20, "crop_max_z": 1.00,
                          "band_frame": "base_link", "band_min": 0.0, "band_max": 1.4, "leaf_size": 0.03,
                          "radius_search": 0.10, "min_neighbors": 2,
                          # 车身盒外 1 m 内：0.15 m 内（含自身）不足 10 个点的当噪声删（2026-10-13 用户要求；车周围无物体时那里只有零星反光点）
                          "near_zone_m": 1.0, "near_radius_search": 0.15, "near_min_neighbors": 10}]),
        # 9. 二维 /scan（rviz 看墙、以后备用）
        Node(package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node", name="pointcloud_to_laserscan",
             output="screen", remappings=[("cloud_in", "/rslidar_points_scan"), ("scan", "/scan")],
             parameters=[{"target_frame": "laser_level", "transform_tolerance": 0.01, "min_height": -0.30, "max_height": 1.0,
                          "angle_min": -3.14159, "angle_max": 3.14159, "angle_increment": 0.0087, "scan_time": 0.1,
                          "range_min": 0.2, "range_max": 80.0, "use_inf": True, "queue_size": 1}]),
    ])
