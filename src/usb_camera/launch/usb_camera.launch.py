"""从 YAML 和显式启动参数配置原生 JPEG 采集节点。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_CAPTURE_ARGUMENTS = {
    "video_device": (str, "V4L2 主视频节点的物理端口路径"),
    "width": (int, "图像宽度，单位为像素"),
    "height": (int, "图像高度，单位为像素"),
    "fps": (int, "每秒采集帧数"),
    "frame_id": (str, "图像消息的光学坐标系名称"),
    "publish_reliability": (str, "可靠性策略，reliable 或 best_effort"),
}


def _camera_node(context):
    """启动相机，并将非空启动参数应用到 YAML 配置之上。"""
    config = Path(LaunchConfiguration("config").perform(context))
    if not config.is_file():
        raise ValueError(f"相机参数文件不存在: {config}")
    namespace = LaunchConfiguration("namespace").perform(context)
    overrides = {}
    for name, (value_type, _) in _CAPTURE_ARGUMENTS.items():
        value = LaunchConfiguration(name)
        if value.perform(context):
            overrides[name] = ParameterValue(value, value_type=value_type)
    return [Node(
        package="usb_camera",
        executable="usb_camera_node",
        namespace=namespace,
        output="screen",
        parameters=[str(config), overrides],
        on_exit=Shutdown(reason=f"USB 相机节点已退出 {namespace}"),
    )]


def generate_launch_description():
    """声明相机 YAML 路径和可逐项覆盖的采集参数。"""
    share = Path(get_package_share_directory("usb_camera"))
    arguments = [
        DeclareLaunchArgument("config", default_value=str(share / "config" / "usb_camera.yaml"),
                              description="相机参数 YAML 文件"),
        DeclareLaunchArgument("namespace", default_value="/usb_camera",
                              description="相机节点和话题的命名空间"),
    ]
    arguments.extend(
        DeclareLaunchArgument(name, default_value="", description=description)
        for name, (_, description) in _CAPTURE_ARGUMENTS.items()
    )
    return LaunchDescription([*arguments, OpaqueFunction(function=_camera_node)])
