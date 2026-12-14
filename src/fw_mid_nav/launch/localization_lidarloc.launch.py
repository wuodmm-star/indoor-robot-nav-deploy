# FW-mid 定位（可选，fw_mid.launch.py localizer:=lidarloc 时用）：2D 地图（给规划用）+ lidar_localization_ros2 3D 定位（发 map→odom）。
# lidar_localization_ros2：rsasaki0109 开源（BSD-2），v1.3.0（3878a7a），装在 ~/lidarloc_ws（.bashrc 里已 source）。
# 开机自动找位置：先校验上次保存的位置 → 不行就全局搜索（2D 栅格 BBS 粗搜 + 3D NDT 打分，带安全检查）→ 自己发 /initialpose；
# 都不可靠时不乱猜，日志提示后需在 rviz 用 "2D Pose Estimate" 手点。运行中定位丢了还会按同样的安全检查自动找回（G3）。
# 下面参数由其 quickstart.py --dry-run 按本车生成（2026-10-13）：点云 /cloud_registered_body（FAST-LIO 去畸变）、
# 用 FAST-LIO 的 odom→base_link 做预测（IMU 已在 FAST-LIO 里融合，这里不再重复接 IMU）、打分高度固定 map z=0。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

QUICKSTART_ARGS = {
        "profile": "nav2",
        "g2_candidate_source": "bbs",
        "cloud_topic": "/cloud_registered_body",
        "imu_topic": "/rslidar_imu_init",
        "pose_topic": "/localization/pose_with_covariance",
        "global_frame_id": "map",
        "odom_frame_id": "odom",
        "base_frame_id": "base_link",
        "lidar_frame_id": "body",
        "imu_frame_id": "laser_link",
        "use_sim_time": "false",
        "publish_lidar_tf": "false",
        "publish_imu_tf": "false",
        "restore_saved_pose": "true",
        "initial_pose_preconfigured": "false",
        "enable_global_initialization": "true",
        "enable_g3_recovery": "true",
        "start_rviz": "false",
        "run_bringup_check": "false",
        "saved_pose_max_age_sec": "0.0",
        "min_candidate_score": "0.6",
        "min_score_margin": "0.05",
        "max_candidate_age_sec": "30.0",
        "global_query_timeout_sec": "30.0",
        "verification_samples": "3",
        "verification_fitness_threshold": "1.5",
        "max_global_attempts": "6",
        "global_consensus_samples": "2",
        "global_consensus_translation_m": "2.0",
        "global_consensus_yaw_deg": "20.0",
        "registration_fitness_high_confidence_threshold": "1000000000.0",
        "g2_use_cpp_backend": "true",
        "g2_enable_registration_scoring": "true",
        "require_global_registration_scoring": "true",
        "g2_registration_score_gate": "6.0",
        "g2_registration_refine_candidates": "false",
        "g2_registration_seed_z_m": "0.0",
        "g2_registration_sensor_height_m": "-1.0",
        "g2_max_scan_points": "256",
        "g2_angular_resolution_deg": "5.0",
        "g2_max_candidates": "8",
        "g2_nms_radius_m": "3.0",
        "g2_route_time_radius_sec": "20.0",
        "g2_route_min_spacing_m": "8.0",
        "g2_route_max_poses": "32",
        "g2_route_yaw_offsets_deg": "-15,0,15",
        "g2_route_lateral_offsets_m": "-2,0,2",
        "g2_route_longitudinal_offsets_m": "-1,0,1",
        "supervisor_min_candidate_score": "0.15",
        "supervisor_query_timeout_sec": "45.0",
        "supervisor_max_walk_candidates": "4",
        "supervisor_recovery_fitness_threshold": "1.5",
        "supervisor_settle_timeout_sec": "20.0",
        "supervisor_recovery_confirmation_samples": "3",
        "supervisor_enable_seed_motion_compensation": "true",
        "supervisor_confirm_cross_check": "true",
        "supervisor_prefer_reset_default_z_m": "false",
}


def generate_launch_description():
    arg = LaunchConfiguration
    pkg = get_package_share_directory("fw_mid_nav")
    qs = os.path.join(get_package_share_directory("lidar_localization_ros2"), "launch", "quickstart.launch.py")
    launch_args = dict(QUICKSTART_ARGS)
    launch_args.update({
        "localization_param_dir": os.path.join(pkg, "config", "lidarloc_localization.yaml"),
        "map_path": arg("map_3d"),
        "occupancy_yaml": arg("map_file"),     # 全局搜索直接用 slam_toolbox 建的 2D 图（与 3D 图同一坐标系）
        "pose_state_path": "/home/robot/.local/state/lidar_localization_ros2/site_3d.json",
    })
    return LaunchDescription([
        DeclareLaunchArgument("map_file", default_value="/home/robot/maps/site.yaml"),
        DeclareLaunchArgument("map_3d", default_value="/home/robot/maps/site_3d.pcd"),
        # 2D 地图服务（与 localization.launch.py 相同）
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{"yaml_filename": arg("map_file"), "use_sim_time": False}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"autostart": True, "node_names": ["map_server"]}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(qs), launch_arguments=launch_args.items()),
    ])
