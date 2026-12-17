"""启动 RM75、Dex1-1 串口夹爪和可选的 USB 相机。"""

from pathlib import Path
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


class _CameraLoader(yaml.SafeLoader):
    """防止重复的相机名或参数被 YAML 静默覆盖。"""

    def construct_mapping(self, node, deep=False):
        mapping = super().construct_mapping(node, deep=deep)
        if len(mapping) != len(node.value):
            raise ValueError(f"存在重复配置项（第 {node.start_mark.line + 1} 行起）")
        return mapping


def _enabled_cameras(config):
    """读取清单并校验条目结构，禁用的相机可以省略设备参数。"""
    try:
        manifest = yaml.load(config.read_text(encoding="utf-8"), Loader=_CameraLoader)
    except (OSError, yaml.YAMLError, ValueError) as error:
        raise ValueError(f"无法读取相机清单 {config}: {error}") from error
    if not isinstance(manifest, dict) or not isinstance(manifest.get("cameras"), dict):
        raise ValueError(f"{config} 需要 cameras 映射")

    allowed = {"enabled", "video_device", "frame_id", "width", "height", "fps", "publish_reliability"}
    for name, settings in manifest["cameras"].items():
        if not isinstance(name, str) or not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_]*", name):
            raise ValueError(f"{config} 相机名称无效: {name}")
        if not isinstance(settings, dict) or not isinstance(settings.get("enabled", True), bool):
            raise ValueError(f"{name} 需要参数映射，enabled 必须是布尔值")
        unknown = settings.keys() - allowed
        if unknown:
            raise ValueError(f"{name} 未知相机参数: {unknown}")
        if settings.get("enabled", True):
            yield name, settings


def _camera_instances(config):
    """在启动前校验采集参数，确保设备和坐标系各自唯一。"""
    instances = []
    devices = set()
    frames = set()
    for name, settings in _enabled_cameras(config):
        device = settings.get("video_device")
        if not isinstance(device, str) or not re.fullmatch(r"/dev/v4l/by-path/[^/]+-video-index0", device):
            raise ValueError(f"{name} video_device 必须为 /dev/v4l/by-path/*-video-index0")
        if device in devices:
            raise ValueError(f"{name} video_device 重复: {device}")
        devices.add(device)
        frame = settings.get("frame_id", f"{name}_camera_optical_frame")
        if not isinstance(frame, str) or not frame.strip() or frame in frames:
            raise ValueError(f"{name} frame_id 无效或重复: {frame}")
        frames.add(frame)
        for key in ("width", "height", "fps"):
            if key not in settings:
                continue
            value = settings[key]
            if type(value) is not int or not 0 < value <= 0xFFFFFFFF:
                raise ValueError(f"{name} {key} 必须为正的 32 位无符号整数")
        if settings.get("publish_reliability", "reliable") not in ("reliable", "best_effort"):
            raise ValueError(f"{name} publish_reliability 必须为 reliable 或 best_effort")

        arguments = {key: str(value) for key, value in settings.items() if key != "enabled"}
        arguments.update(namespace=f"/usb_camera/{name}", frame_id=frame)
        instances.append(arguments)
    if not instances:
        raise ValueError(f"{config} 没有启用任何 USB 相机")
    return instances


def _camera_actions(context):
    """先校验全部相机，再为每个实例创建独立的启动作用域和对应的节点名。"""
    if not IfCondition(LaunchConfiguration("enable_usb_camera")).evaluate(context):
        return [], []
    legacy = LaunchConfiguration("camera_config").perform(context)
    manifest = LaunchConfiguration("cameras_config").perform(context)
    if legacy and manifest:
        raise ValueError("camera_config 和 cameras_config 不能同时指定")

    share = Path(get_package_share_directory("usb_camera"))
    config = Path(legacy) if legacy else share / "config/usb_camera.yaml"
    if not config.is_file():
        raise ValueError(f"相机参数文件不存在: {config}")
    if legacy:
        instances = [{"namespace": "/usb_camera"}]
    else:
        bringup = Path(get_package_share_directory("robot_control_bringup"))
        instances = _camera_instances(Path(manifest) if manifest else bringup / "config/usb_cameras.yaml")

    launch_file = str(share / "launch/usb_camera.launch.py")
    actions = []
    nodes = []
    for arguments in instances:
        camera = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={"config": str(config), **arguments}.items(),
        )
        actions.append(GroupAction([camera]))
        nodes.append(f"{arguments['namespace']}/usb_camera_node")
    return actions, nodes


def _launch_devices(context, driver_share, gripper_share):
    """先校验相机清单，再加载各设备的启动文件。"""
    camera_actions, camera_nodes = _camera_actions(context)
    return [
        GroupAction([
            SetParameter(name="enable_robot_control_services", value=True),
            SetEnvironmentVariable("RM_DRIVER_ENABLE_ELECTRONIC_FENCE_ON_STARTUP", "true"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(driver_share / "launch/rm_75_driver.launch.py")),
                launch_arguments={"arm_config": LaunchConfiguration("arm_config")}.items()),
        ]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(gripper_share / "launch/gripper.launch.py")),
            launch_arguments={
                "config_file": LaunchConfiguration("gripper_config_file"),
                "network_interface": LaunchConfiguration("gripper_network_interface"),
            }.items()),
        *camera_actions,
        Node(package="robot_control_bringup", executable="interface_summary.py",
             arguments=["/rm_driver", "/dex1_gripper_node", *camera_nodes], output="screen"),
    ]


def generate_launch_description():
    """声明组合启动参数并按选项加载各设备节点。"""
    driver_share = Path(get_package_share_directory("rm_driver"))
    gripper_share = Path(get_package_share_directory("unitree_gripper"))
    return LaunchDescription([
        DeclareLaunchArgument("arm_config", default_value=str(
            driver_share / "config/rm_75_config.yaml"), description="RM75 的 IP、UDP 和七轴配置"),
        DeclareLaunchArgument("gripper_config_file", default_value=str(
            gripper_share / "config/gripper.yaml"), description="Dex1-1 串口与控制参数 YAML 文件"),
        DeclareLaunchArgument("gripper_network_interface", default_value="",
                              description="已弃用：保留用于兼容旧启动命令，不参与串口选择"),
        DeclareLaunchArgument("enable_usb_camera", default_value="false", choices=["true", "false"],
                              description="开启 USB 相机"),
        DeclareLaunchArgument("camera_config", default_value="",
                              description="旧版单相机 ROS 参数文件，保留原话题"),
        DeclareLaunchArgument("cameras_config", default_value="",
                              description="USB 相机清单，留空使用组合启动包的 usb_cameras.yaml"),
        OpaqueFunction(function=_launch_devices, args=[driver_share, gripper_share]),
    ])
