"""通过本机串口启动 Unitree Dex1-1 直控 ROS 2 节点。"""

import os
from pathlib import Path
from typing import List, Sequence

import yaml
from ament_index_python.packages import get_package_share_directory
import launch.logging
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_PORT_PATTERNS = ("ttyUSB*", "ttyCH343USB*", "ttyACM*")


def _configured_serial_ports(config_path: Path) -> List[str]:
    """从 ROS 参数文件读取可选 serial_ports 列表；未配置或空列表表示自动发现。"""
    if not config_path.is_file() or not os.access(config_path, os.R_OK):
        raise RuntimeError(f"夹爪配置文件不存在或不可读: {config_path}")
    try:
        config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise RuntimeError(f"无法读取夹爪配置文件 {config_path}: {error}") from error
    if not isinstance(config, dict):
        raise RuntimeError(f"夹爪配置文件格式无效: {config_path}")
    node_config = config.get("dex1_gripper_node")
    if not isinstance(node_config, dict):
        raise RuntimeError(f"配置文件缺少 dex1_gripper_node 节: {config_path}")
    parameters = node_config.get("ros__parameters")
    if not isinstance(parameters, dict):
        raise RuntimeError(f"配置文件缺少 ros__parameters 节: {config_path}")

    serial_ports = parameters.get("serial_ports", [])
    if serial_ports is None:
        return []
    if not isinstance(serial_ports, list):
        raise RuntimeError(f"serial_ports 必须是字符串列表: {config_path}")
    cleaned: List[str] = []
    for item in serial_ports:
        if not isinstance(item, str) or not item.strip():
            raise RuntimeError(f"serial_ports 中存在空或非字符串路径: {config_path}")
        cleaned.append(item.strip())
    return cleaned


def _validate_serial_ports(
    serial_ports: Sequence[str] = (),
    dev_root: Path = Path("/dev"),
) -> None:
    """确认显式配置的串口或自动发现的串口至少有一个可读写的字符设备。"""
    if serial_ports:
        for raw in serial_ports:
            candidate = Path(raw).expanduser()
            if not candidate.exists():
                raise RuntimeError(f"指定的夹爪串口不存在: {raw}")
            if not candidate.is_char_device():
                raise RuntimeError(f"指定路径不是串口字符设备: {raw}")
            if not os.access(candidate, os.R_OK | os.W_OK):
                raise RuntimeError(f"当前用户无权读写指定的夹爪串口: {raw}")
        return

    ports = sorted({
        path
        for pattern in DEFAULT_PORT_PATTERNS
        for path in dev_root.glob(pattern)
        if path.is_char_device()
    })
    if not ports:
        raise RuntimeError("未发现夹爪串口（ttyUSB*、ttyCH343USB*、ttyACM*）")
    accessible = [path for path in ports if os.access(path, os.R_OK | os.W_OK)]
    if not accessible:
        raise RuntimeError(
            "当前用户无权读写任何夹爪串口: "
            + ", ".join(str(path) for path in ports)
        )


def _validate_no_running_server(proc_root: Path = Path("/proc")) -> None:
    """拒绝在旧厂商服务端仍运行时启动串口直控节点，避免争抢串口。"""
    for process in proc_root.iterdir():
        if not process.name.isdigit():
            continue
        try:
            executable = os.readlink(process / "exe")
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if Path(executable.removesuffix(" (deleted)")).name == "dex1_1_gripper_server":
            raise RuntimeError(
                f"检测到旧夹爪服务端 dex1_1_gripper_server 正在运行（PID {process.name}），"
                "拒绝打开串口。请先停止旧服务端后重试。"
            )


def _launch_gripper(context):
    """解析串口配置与已弃用的网卡参数，仅启动直控 ROS 节点。"""
    _validate_no_running_server()
    share = Path(get_package_share_directory("unitree_gripper"))
    sdk_library = share / "vendor" / "lib" / "libUnitreeMotorSDK_Arm64.so"
    if not sdk_library.is_file():
        raise RuntimeError(f"夹爪安装文件缺失: {sdk_library}；请重新构建 unitree_gripper")

    config_path = Path(
        LaunchConfiguration("config_file").perform(context)
    ).expanduser().resolve()
    serial_ports = _configured_serial_ports(config_path)
    _validate_serial_ports(serial_ports)

    actions = []
    deprecated_network = LaunchConfiguration("network_interface").perform(context).strip()
    if deprecated_network:
        notice = (
            f"launch 参数 network_interface='{deprecated_network}' 已弃用，"
            "夹爪现已直接通过串口控制；请改用 config_file 指定串口配置。"
        )
        launch.logging.get_logger("unitree_gripper.launch").warning(notice)
        actions.append(LogInfo(msg=f"迁移提示: {notice}"))

    node = Node(
        package="unitree_gripper",
        executable="gripper_node",
        name="dex1_gripper_node",
        parameters=[str(config_path)],
        output="screen",
    )
    actions.extend([
        node,
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason="夹爪控制节点已退出"))],
        )),
    ])
    return actions


def generate_launch_description() -> LaunchDescription:
    """声明配置文件和兼容网卡参数，仅启动串口直控节点。"""
    share = Path(get_package_share_directory("unitree_gripper"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=str(share / "config" / "gripper.yaml"),
            description="Dex1-1 串口与控制参数 YAML 文件",
        ),
        DeclareLaunchArgument(
            "network_interface",
            default_value="",
            description="已弃用：保留用于兼容旧启动命令，不参与串口选择",
        ),
        OpaqueFunction(function=_launch_gripper),
    ])
