"""一键起视觉（C++ 版）：自瞄节点 + 实时显示节点。

用法::

    ros2 launch robomini_vision_cpp vision.launch.py                 # 只识别+显示，不开火
    ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2  # 对准 + 开火
    ros2 launch robomini_vision_cpp vision.launch.py record:=true     # 顺便录展示视频
    ros2 launch robomini_vision_cpp vision.launch.py headless:=true   # 远程/无 DISPLAY

注意：use_sim_time 必须为 true，否则消息戳与 /clock 对不上。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_nodes(context):
    config_file = LaunchConfiguration("config_file").perform(context)
    if not config_file:
        config_file = os.path.join(
            get_package_share_directory("robomini_vision_cpp"), "config", "aim_params.yaml"
        )
    control_mode = int(LaunchConfiguration("control_mode").perform(context))
    publish_debug = LaunchConfiguration("publish_debug").perform(context).lower() in ("1", "true", "yes")
    record = LaunchConfiguration("record").perform(context).lower() in ("1", "true", "yes")
    record_path = LaunchConfiguration("record_path").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() in ("1", "true", "yes")
    snapshot_dir = LaunchConfiguration("save_snapshot_dir").perform(context)
    snapshot_interval = float(LaunchConfiguration("snapshot_interval_s").perform(context))

    aim = Node(
        package="robomini_vision_cpp",
        executable="auto_aim",
        name="robomini_auto_aim",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "config_file": config_file,
                "control_mode": control_mode,
                "publish_debug": publish_debug,
            }
        ],
    )
    view = Node(
        package="robomini_vision_cpp",
        executable="debug_view",
        name="robomini_debug_view",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "record_path": record_path if record else "",
                "headless": headless,
                "save_snapshot_dir": snapshot_dir,
                "snapshot_interval_s": snapshot_interval,
            }
        ],
    )
    return [aim, view]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value="", description="参数 YAML（空=包内默认）"),
            DeclareLaunchArgument("control_mode", default_value="1", description="0 不动 / 1 对准 / 2 对准+开火"),
            DeclareLaunchArgument("publish_debug", default_value="true", description="是否发布标注图"),
            DeclareLaunchArgument("record", default_value="false", description="是否录像"),
            DeclareLaunchArgument("record_path", default_value="/tmp/robomini_vision.mp4", description="录像输出路径"),
            DeclareLaunchArgument("headless", default_value="false", description="无窗口模式（服务器/远程）"),
            DeclareLaunchArgument("save_snapshot_dir", default_value="", description="抓图保存目录（空=不抓）"),
            DeclareLaunchArgument("snapshot_interval_s", default_value="0.0",
                                  description=">0 时每隔 N 秒自动抓一张（0=只在按 s 时抓）"),
            OpaqueFunction(function=_make_nodes),
        ]
    )
