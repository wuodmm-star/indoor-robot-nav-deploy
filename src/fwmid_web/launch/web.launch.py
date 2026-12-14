"""网页客户端：rosbridge（WebSocket 9090，10-27 起只收页面 → 车的指令）+ 网页服务（http 8090：静态页面 + /api/live 等）"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = {"use_sim_time": ParameterValue(LC("sim"), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"), DeclareLaunchArgument("port", default_value="8090"),
        DeclareLaunchArgument("ws_port", default_value="9090"),
        # 10-28：网页服务默认用 C++ 版（fwmid_web_cpp，接口与页面不变；CPU 约 7% → 1%、内存 227 → 57 MB）；cpp:=false 切回 Python 版
        DeclareLaunchArgument("cpp", default_value="true"),
        Node(package="rosbridge_server", executable="rosbridge_websocket", name="rosbridge_websocket", output="screen",
             # 服务调用各开一个线程、最多等 5 s：默认是在主线程里无限等，某个服务不回应时整个 rosbridge 卡死，网页急停也发不出去
             parameters=[{**sim, "port": ParameterValue(LC("ws_port"), value_type=int), "call_services_in_new_thread": True,
                          "default_call_service_timeout": 5.0, "send_action_goals_in_new_thread": True}]),
        # rosapi：给网页查"车上在跑哪些节点 / 谁订阅了某个话题"（标准 rosbridge 启动文件也会带它）
        # 10-27 降负载：rosapi 不再起（页面查节点改成网页服务 /api/live 里给）
        Node(package="fwmid_web_cpp", executable="web_server", name="fwmid_web_server", output="screen", condition=IfCondition(LC("cpp")),
             parameters=[{**sim, "port": ParameterValue(LC("port"), value_type=int)}]),
        Node(package="fwmid_web", executable="web_server", name="fwmid_web_server", output="screen", condition=UnlessCondition(LC("cpp")),
             parameters=[{**sim, "port": ParameterValue(LC("port"), value_type=int)}]),
    ])
