"""启动 RM75、Dex1-1 串口夹爪和可选的末端 USB 相机。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def _launch_devices(context, driver_share, gripper_share):
    """先校验可选相机的配置路径，再加载各设备的启动文件。"""
    camera_actions = []
    if IfCondition(LaunchConfiguration("enable_usb_camera")).evaluate(context):
        camera_share = Path(get_package_share_directory("usb_camera"))
        override = LaunchConfiguration("camera_config").perform(context)
        config = Path(override) if override else camera_share / "config/usb_camera.yaml"
        if not config.is_file():
            raise ValueError(f"相机参数文件不存在: {config}")
        camera_actions.append(GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(camera_share / "launch/usb_camera.launch.py")),
                launch_arguments={"config": str(config)}.items(),
            ),
        ]))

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
                              description="开启末端 USB 相机"),
        DeclareLaunchArgument("camera_config", default_value="",
                              description="末端 USB 相机参数 YAML 文件，留空使用相机包配置"),
        OpaqueFunction(function=_launch_devices, args=[driver_share, gripper_share]),
    ])
