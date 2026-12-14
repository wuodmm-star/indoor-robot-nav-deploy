# FW-mid 一键启动：底盘+雷达+FAST-LIO → 3D 定位 → Nav2 导航 → rviz。
#   ros2 launch fw_mid_nav fw_mid.launch.py                # 全开（带 rviz，在机器人桌面显示）
#   ros2 launch fw_mid_nav fw_mid.launch.py rviz:=false    # SSH 下不开 rviz
#   ros2 launch fw_mid_nav fw_mid.launch.py localizer:=lidarloc   # 3D 定位换成 lidar_localization_ros2（开机自动找位置）
#   ros2 launch fw_mid_nav fw_mid.launch.py localizer:=hdl        # 退回 hdl（10-29 之前的默认；localizer 照旧影子并行）
# 启动后：rviz 里先看激光点是否贴墙，不贴就 "2D Pose Estimate" 给个大致位置；再用 "2D Goal Pose" 下目标。
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # 10-28：FASTLIO2_ROS2 localizer 影子定位（~/ext_ws 的 fwmid_loc_adapter，start_all.sh 会 source）：和 hdl 并行，
    #   只发 /localizer_shadow/odom、对比写 ~/fw_runs/loc_shadow/*.csv，不碰 TF。找不到包就不起；关：loc_shadow:=false
    try:
        shadow_launch = os.path.join(get_package_share_directory("fwmid_loc_adapter"), "launch", "loc_shadow.launch.py")
    except PackageNotFoundError:
        shadow_launch = None
    arg = LaunchConfiguration
    pkg = get_package_share_directory("fw_mid_nav")
    inc = lambda name, args=None: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, "launch", name)), launch_arguments=(args or {}).items())
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gear", default_value="6"),
        # 2026-10-16 用户定"用最新的"：10-14 新图（3D/2D 同坐标系已离线核对）。旧 10-13 图仍在 ~/maps/site.yaml / site_3d.pcd
        # 2026-10-31 用户"换"：10-31 15:38 新建的图（~/maps/new_20261031，2D slam_toolbox + 3D FAST-LIO 同一趟建、3D 已平移到地图系）。
        #   旧 10-14 图仍在 ~/maps/fw_20261014b.yaml / new_20261014b/site_3d.pcd；退回把下面两行改回去（备份 fw_mid.launch.py.bak_20261031_map）
        DeclareLaunchArgument("map_file", default_value="/home/robot/maps/fw_20261022.yaml"),   # = new_20261031/site 的副本；巡逻程序按 ~/maps/<图名>.pgm 读图，图名不能和旧图 site 重名
        DeclareLaunchArgument("map_3d", default_value="/home/robot/maps/fw_20261022_3d.pcd"),  # 59 车自己的图
        # 3D 定位用哪个：hdl（hdl_localization，需在 rviz 手点初始位置）/ lidarloc（lidar_localization_ros2，开机自动找位置）
        # 10-29 默认改 fastlio2（用户选"影子定位接管"）：13:50 hdl 在 (10, -5.5) 一带一步跳 0.76 m、之后偏 0.46 m，激光贴墙只剩 6%；
        #   同一路点云的 FASTLIO2 localizer 没跳（贴墙 74%）；10-28 15:24 同一片也偏过 0.4~0.5 m。
        #   fastlio2 = 2D 地图照起、不起 hdl，localizer + 适配节点 mode=active 发 map→odom 和 /localization/pose_with_covariance（网页读这个）；
        #   开机初值 = 上次配准成功的位置（~/.ros/fw_last_loc_pose.txt），配不上就等网页"设初始位置"。退回：localizer:=hdl
        DeclareLaunchArgument("localizer", default_value="fastlio2"),   # 10-17：试过默认 lidarloc——三次自动定位一次偏 30 cm、一次偏 4 m、车挪走后不跟（丢了也不知道）→ 退回 hdl，hdl 开机自动定位见 localization.launch.py（hdl_global_localization）
        DeclareLaunchArgument("loc_shadow", default_value="true"),
        GroupAction([inc("bringup.launch.py", {"gear": arg("gear")})]),
        # 3D 定位要等 FAST-LIO 先跑起来（odom→base_link 有了才能发 map→odom）
        TimerAction(period=5.0, actions=[
            GroupAction([inc("localization.launch.py", {"map_file": arg("map_file"), "map_3d": arg("map_3d"),
                                                        "hdl": PythonExpression(["'true' if '", arg("localizer"), "' == 'hdl' else 'false'"])})],
                        condition=IfCondition(PythonExpression(["'", arg("localizer"), "' in ('hdl', 'fastlio2')"]))),
            # scoped=False：lidar_localization_ros2 的 quickstart.launch.py 有延时 3 s 才读的参数（run_bringup_check 等），
            # 分组若收回参数，延时步骤会因"参数不存在"抛异常并让整个 launch 关闭（2026-10-13 实测）
            GroupAction([inc("localization_lidarloc.launch.py", {"map_file": arg("map_file"), "map_3d": arg("map_3d")})],
                        scoped=False, condition=LaunchConfigurationEquals("localizer", "lidarloc"))]
            + ([GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(shadow_launch), launch_arguments={
                                 "map_3d": arg("map_3d"),
                                 "mode": PythonExpression(["'active' if '", arg("localizer"), "' == 'fastlio2' else 'shadow'"])}.items())],
                            condition=IfCondition(PythonExpression(["'", arg("localizer"), "' == 'fastlio2' or '", arg("loc_shadow"), "' == 'true'"])))]
               if shadow_launch else [])),
        TimerAction(period=8.0, actions=[GroupAction([inc("navigation.launch.py")])]),
        Node(package="rviz2", executable="rviz2", name="rviz2", condition=IfCondition(arg("rviz")),
             arguments=["-d", os.path.join(pkg, "rviz", "nav.rviz")]),
    ])
