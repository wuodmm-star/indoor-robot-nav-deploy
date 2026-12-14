# FW-mid 定位：2D 地图（给规划用）+ hdl 3D 点云定位（发 map→odom）。
# 默认地图 = 周一早上调好时那对旧图 site.yaml + site_3d.pcd（2026-10-13 用户定）。
# 车不在地图原点时：rviz 点 "2D Pose Estimate" 给个大致位置（偏 1 m / 20° 以内都能在 1 s 内收敛，10-13 实测）。
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("map_file", default_value="/home/robot/maps/site.yaml"),
        DeclareLaunchArgument("map_3d", default_value="/home/robot/maps/site_3d.pcd"),
        # 2026-10-27 高效定位：hdl 的地图匹配（NDT，每帧 ~55% CPU）只用来纠 FAST-LIO 的长期漂移，不用每帧都做。
        #   hdl_hz:=2.0（默认）= 输入点云限流到 2 Hz（topic_tools throttle，按字节转发不解析）；fast-lio 照样 10 Hz 发 odom→base_link，
        #   hdl 的 map→odom 时间戳本来就往后标 1 s（tf_time_offset），0.5 s 一更新 map→base_link 也不会变旧。
        #   hdl_hz:=0 = 回到原来每帧都匹配。
        # 10-27 实测 2 Hz 不行：静止时 map→odom 在 88.2°/93.9° 两个解间每次来回跳，一分钟内定位跑飞 2.4 m / 94°（fast-lio 里程计不动）。
        #   每帧匹配时滤波器能把双解压住，降频就压不住。默认退回 0（每帧匹配）；要再试降频先解决双解（换配准方法/加迭代）
        DeclareLaunchArgument("hdl_hz", default_value="0"),
        # 10-29：hdl:=false 只起 2D 地图服务、不起 hdl（3D 定位交给 FASTLIO2 localizer 接管，见 fw_mid.launch.py localizer:=fastlio2）
        DeclareLaunchArgument("hdl", default_value="true"),
        Node(package="topic_tools", executable="throttle", name="hdl_input_throttle", output="screen",
             arguments=["messages", "/cloud_registered_body", arg("hdl_hz"), "/cloud_registered_body_hdl"],
             condition=IfCondition(PythonExpression(["float('", arg("hdl_hz"), "') > 0 and '", arg("hdl"), "' == 'true'"]))),
        # 2D 地图服务（生命周期节点，由下面的 lifecycle_manager 拉起）
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{"yaml_filename": arg("map_file"), "use_sim_time": False}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"autostart": True, "node_names": ["map_server"]}]),
        # hdl 3D 定位：全局地图服务 + 定位节点放在同一个进程（点云直接传，不走序列化）
        ComposableNodeContainer(
            name="hdl_container", namespace="", package="rclcpp_components", executable="component_container",
            output="screen", condition=IfCondition(arg("hdl")),
            composable_node_descriptions=[
                ComposableNode(
                    package="hdl_localization", plugin="hdl_localization::GlobalmapServerNodelet", name="globalmap_server",
                    parameters=[{"globalmap_pcd": arg("map_3d"), "convert_utm_to_local": False, "downsample_resolution": 0.1}]),
                ComposableNode(
                    package="hdl_localization", plugin="hdl_localization::HdlLocalizationNodelet", name="hdl_localization",
                    # 输入用 FAST-LIO 去畸变后的点云（10-10 实测：转动抖动 2.12°→1.52°，精度不变）
                    remappings=[("/velodyne_points", PythonExpression(["'/cloud_registered_body_hdl' if float('", arg("hdl_hz"), "') > 0 else '/cloud_registered_body'"])),
                                ("/odom", "/hdl_localization/odom"),          # 原名 /odom 会和轮速里程计冲突
                                ("/status", "/hdl_localization/status"),
                                ("/aligned_points", "/hdl_localization/aligned_points")],
                    parameters=[{
                        "odom_child_frame_id": "base_link",
                        "robot_odom_frame_id": "odom",                 # 有 odom→base_link 时发 map→odom
                        "enable_robot_odometry_prediction": True,      # 用 FAST-LIO 里程计做预测
                        "use_imu": False,
                        "cool_time_duration": 0.5,
                        "reg_method": "NDT_OMP",
                        # DIRECT1（2026-10-13 实测）：DIRECT7 静止时在两个朝向解间跳（相邻帧中位 0.66°、最大 2.5°），
                        # DIRECT1 为 0.05° / 0.46°；初值偏 0.5 m/10°、1 m/20° 都在 1 s 内收敛到 2 cm
                        "ndt_neighbor_search_method": "DIRECT1",
                        "ndt_neighbor_search_radius": 2.0,
                        "ndt_resolution": 1.0,
                        "downsample_resolution": 0.1,
                        # map→odom 时间戳往后标 1 s（定位结果晚 0.2~0.7 s；不标的话导航查当前位置外推失败）
                        "tf_time_offset": 1.0,
                        "specify_init_pose": True,
                        "init_pos_x": 0.0, "init_pos_y": 0.0, "init_pos_z": 0.0,
                        "init_ori_w": 1.0, "init_ori_x": 0.0, "init_ori_y": 0.0, "init_ori_z": 0.0,
                        # 不启用全局重定位（只在调用 /relocalize 时才用；它要另起 hdl_global_localization 节点）。
                        # 车不在地图原点时用 rviz "2D Pose Estimate" 给初始位置
                        "use_global_localization": False,
                    }]),
            ]),
    ])
