"""真车：车头小摄像头认垃圾（front_detector，节点名 front_det → /front_det/detections、/front_det/debug_image/compressed）。
只开摄像头和识别，不动车、不动臂。摄像头位置/焦距未标定时用估计值，标定后在这里改。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    f = lambda k: ParameterValue(LC(k), value_type=float)
    return LaunchDescription([
        # 2026-10-21：按 by-id 固定车头相机（LRCP 500W）。设备号会变（10-17 video0 → 10-21 video6），
        # 别写死 /dev/videoN：/dev/video0 现在是腕上 D435，被 perception.service 独占。
        DeclareLaunchArgument("device", default_value="/dev/v4l/by-id/usb-YOUR_CAMERA-video-index0"),
        DeclareLaunchArgument("conf", default_value="0.30"),
        # 2026-10-22：80 cm 地砖标定候选；cam_pitch 正值向下，cam_yaw 正值朝 base_link +y。
        DeclareLaunchArgument("cam_z", default_value="0.434"), DeclareLaunchArgument("cam_pitch_deg", default_value="-0.6785"),
        DeclareLaunchArgument("cam_yaw_deg", default_value="0.8588"),
        DeclareLaunchArgument("distortion_k1", default_value="0.03301"), DeclareLaunchArgument("distortion_k2", default_value="-0.03769"),
        DeclareLaunchArgument("cam_x", default_value="0.33"), DeclareLaunchArgument("hfov_deg", default_value="101.4"),
        # 识别模型：s = YOLO-World small（3.6 ms）；m = medium（2 m 外透明杯子 s 认不出、m+切块 0.2~0.3，10-17 本机实拍图试）
        DeclareLaunchArgument("model", default_value="s"),
        Node(package="fwmid_trash", executable="front_detector", name="front_det", output="screen",
             parameters=[{"device": LC("device"), "conf": f("conf"), "cam_z": f("cam_z"), "cam_pitch_deg": f("cam_pitch_deg"),
                          "cam_yaw_deg": f("cam_yaw_deg"), "distortion_k1": f("distortion_k1"), "distortion_k2": f("distortion_k2"),
                          "cam_x": f("cam_x"), "hfov_deg": f("hfov_deg"), "fx": 499.6, "fy": 500.0, "cx": 634.0, "cy": 358.2,
                          "engine": ParameterValue(["~/fwmid_models/yolo_world/yolov8", LC("model"), "-worldv2_trash_fp16.engine"], value_type=str),
                          "classes": ParameterValue(["~/fwmid_models/yolo_world/yolov8", LC("model"), "-worldv2_trash_classes.json"], value_type=str)}]),
    ])
