"""验证组合启动的设备选项、参数转发和退出处理。"""

import os
from pathlib import Path
import pty
import runpy

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch.utilities import perform_substitutions, visit_all_entities_and_collect_futures


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch/rm75_dex1.launch.py"


def first_device_command(monkeypatch, **launch_configs):
    class ProcessReached(Exception):
        pass

    def intercept(action, context):
        raise ProcessReached([perform_substitutions(context, arg) for arg in action.cmd])

    monkeypatch.setattr(ExecuteProcess, "execute", intercept)
    context = LaunchContext()
    context.launch_configurations.update(launch_configs)
    description = runpy.run_path(str(LAUNCH_FILE))["generate_launch_description"]()
    with pytest.raises(ProcessReached) as started:
        visit_all_entities_and_collect_futures(description, context)
    return started.value.args[0]


def collect_device_commands(monkeypatch, *, fence_by_executable=None, **launch_configs):
    commands = []

    def intercept(action, context):
        command = [perform_substitutions(context, arg) for arg in action.cmd]
        commands.append(command)
        if fence_by_executable is not None:
            action.prepare(context)
            fence_by_executable[Path(command[0]).name] = action.process_details["env"].get(
                "RM_DRIVER_ENABLE_ELECTRONIC_FENCE_ON_STARTUP",
            )
        return None

    monkeypatch.setattr(ExecuteProcess, "execute", intercept)
    context = LaunchContext()
    context.launch_configurations.update(launch_configs)
    description = runpy.run_path(str(LAUNCH_FILE))["generate_launch_description"]()
    visit_all_entities_and_collect_futures(description, context)
    return commands


@pytest.mark.parametrize("name", ["absent.yaml", "directory.yaml"])
def test_invalid_arm_config_stops_launch_before_first_device(monkeypatch, tmp_path, name):
    config = tmp_path / name
    if name == "directory.yaml":
        config.mkdir()
    with pytest.raises(RuntimeError, match=str(config)):
        first_device_command(monkeypatch, arm_config=str(config))


@pytest.mark.parametrize("settings", [
    "rm_drivr:\n  ros__parameters:\n    arm_ip: 192.0.2.1\n",
    "rm_driver:\n  arm_ip: 192.0.2.1\n",
    "/**:\n  ros__parameters:\n    use_sim_time: false\n"
    "rm_drivr:\n  ros__parameters:\n    arm_ip: 192.0.2.1\n",
    "rm_driver: [",
])
def test_invalid_arm_yaml_stops_before_first_device(monkeypatch, tmp_path, settings):
    config = tmp_path / "mistyped.yaml"
    config.write_text(settings)
    with pytest.raises(RuntimeError, match=str(config)):
        first_device_command(monkeypatch, arm_config=str(config))


@pytest.mark.parametrize("node", ["/rm_driver", "/**", "/**/rm_driver"])
def test_matching_arm_yaml_reaches_driver(monkeypatch, tmp_path, node):
    config = tmp_path / "matched.yaml"
    config.write_text(f"{node}:\n  ros__parameters:\n    arm_ip: 192.0.2.1\n")
    assert Path(first_device_command(monkeypatch, arm_config=str(config))[0]).name == "rm_driver"


def test_driver_receives_explicit_arm_config(monkeypatch, tmp_path):
    config = tmp_path / "现场 RM75.yaml"
    config.write_text("rm_driver:\n  ros__parameters:\n    arm_ip: 192.0.2.1\n")
    command = first_device_command(monkeypatch, arm_config=str(config))
    assert Path(command[0]).name == "rm_driver"
    assert command[command.index("--params-file") + 1] == str(config)


def test_hardware_launch_forwards_default_and_explicit_gripper_config(monkeypatch, tmp_path):
    """验证默认和显式 gripper_config_file 均送达夹爪节点，同时保留机械臂参数。"""
    gripper_share = Path(get_package_share_directory("unitree_gripper"))
    default_gripper_yaml = (gripper_share / "config/gripper.yaml").resolve()
    arm_cfg = tmp_path / "arm.yaml"
    arm_cfg.write_text("rm_driver:\n  ros__parameters:\n    arm_ip: 192.0.2.2\n")

    m_fd, s_fd = pty.openpty()
    pty_path = os.ttyname(s_fd)
    try:
        # 1. 默认 gripper_config_file（使用 tty 替代物理串口校验）
        glob = Path.glob

        def discover_port(directory, pattern):
            if directory == Path("/dev") and pattern == "ttyUSB*":
                return iter([Path(pty_path)])
            return glob(directory, pattern)

        monkeypatch.setattr(Path, "glob", discover_port)

        cmds_default = collect_device_commands(
            monkeypatch,
            arm_config=str(arm_cfg),
        )
        by_exe_default = {Path(cmd[0]).name: cmd for cmd in cmds_default}
        flag = "enable_robot_control_services:=true"
        assert flag in [arg.lower() for arg in by_exe_default["rm_driver"]]
        assert flag not in [arg.lower() for arg in by_exe_default["gripper_node"]]
        assert set(by_exe_default) == {"rm_driver", "gripper_node"}
        assert by_exe_default["rm_driver"][
            by_exe_default["rm_driver"].index("--params-file") + 1
        ] == str(arm_cfg)
        assert by_exe_default["gripper_node"][
            by_exe_default["gripper_node"].index("--params-file") + 1
        ] == str(default_gripper_yaml)
        # 2. 显式 gripper_config_file 与已弃用 gripper_network_interface 兼容
        explicit_gripper_yaml = tmp_path / "custom_gripper.yaml"
        explicit_gripper_yaml.write_text(
            "dex1_gripper_node:\n  ros__parameters:\n"
            f"    serial_ports: [{pty_path}]\n"
            "    max_speed_rad_s: 2.0\n",
            encoding="utf-8",
        )
        cmds_explicit = collect_device_commands(
            monkeypatch,
            arm_config=str(arm_cfg),
            gripper_config_file=str(explicit_gripper_yaml),
            gripper_network_interface="nonexistent_nic0",
        )
        by_exe_explicit = {Path(cmd[0]).name: cmd for cmd in cmds_explicit}
        assert by_exe_explicit["gripper_node"][
            by_exe_explicit["gripper_node"].index("--params-file") + 1
        ] == str(explicit_gripper_yaml.resolve())
    finally:
        os.close(s_fd)
        os.close(m_fd)


@pytest.mark.parametrize(("enable_camera", "explicit_config"), [
    ("false", True),
    ("true", False),
    ("true", True),
])
def test_hardware_launch_selects_usb_camera(monkeypatch, tmp_path, enable_camera, explicit_config):
    """验证相机配置转发和机械臂启动时的围栏使能。"""
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("RM_DRIVER_ENABLE_ELECTRONIC_FENCE_ON_STARTUP", raising=False)
    camera_config = Path(get_package_share_directory("usb_camera")) / "config/usb_camera.yaml"
    launch_configs = {"enable_usb_camera": enable_camera}
    if explicit_config:
        explicit_path = tmp_path / "现场 相机.yaml"
        if enable_camera == "true":
            explicit_path.write_bytes(camera_config.read_bytes())
        launch_configs["camera_config"] = explicit_path.name
        camera_config = explicit_path

    master, slave = pty.openpty()
    try:
        config = tmp_path / "gripper.yaml"
        config.write_text(f"dex1_gripper_node:\n  ros__parameters:\n    serial_ports: [{os.ttyname(slave)}]\n")
        fence_by_executable = {}
        commands = collect_device_commands(
            monkeypatch, fence_by_executable=fence_by_executable,
            gripper_config_file=str(config), **launch_configs,
        )
        executables = [Path(command[0]).name for command in commands]
        expected = ["rm_driver", "gripper_node"]
        if enable_camera == "true":
            expected.append("usb_camera_node")
        assert sorted(executables) == sorted(expected)
        assert fence_by_executable == {
            executable: "true" if executable == "rm_driver" else None for executable in expected
        }
        if enable_camera == "true":
            command = commands[executables.index("usb_camera_node")]
            params_file = command[command.index("--params-file") + 1]
            assert Path(params_file).resolve() == camera_config.resolve()
            assert "enable_robot_control_services:=true" not in [arg.lower() for arg in command]
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize("name", ["absent.yaml", "directory.yaml"])
def test_invalid_camera_config_stops_launch_before_first_device(monkeypatch, tmp_path, name):
    config = tmp_path / name
    if name == "directory.yaml":
        config.mkdir()
    with pytest.raises(ValueError, match=str(config)):
        first_device_command(monkeypatch, enable_usb_camera="true", camera_config=str(config))


@pytest.mark.parametrize(("exiting_node", "expected"), [
    ("rm_driver", "RM75 驱动已退出"),
    ("gripper_node", "夹爪控制节点已退出"),
    ("usb_camera_node", "末端 USB 相机节点已退出"),
])
def test_device_exit_shuts_down_group(monkeypatch, tmp_path, exiting_node, expected):
    from launch import LaunchDescription, LaunchService
    from launch.actions import OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction
    from launch.event_handlers import OnShutdown
    from launch_ros.substitutions import ExecutableInPackage

    waiting = tmp_path / "waiting"
    waiting.write_text("#!/bin/sh\nexec sleep 20\n")
    waiting.chmod(0o755)

    def substitute_executable(substitution, context):
        executable = perform_substitutions(context, substitution.executable)
        if executable == exiting_node == "usb_camera_node":
            return "/bin/false"
        return "/bin/true" if executable == exiting_node else str(waiting)

    monkeypatch.setattr(ExecutableInPackage, "perform", substitute_executable)
    reasons = []

    def record_shutdown(context):
        reasons.append(context.locals.event.reason)

    master, slave = pty.openpty()
    try:
        config = tmp_path / "gripper.yaml"
        config.write_text(f"dex1_gripper_node:\n  ros__parameters:\n    serial_ports: [{os.ttyname(slave)}]\n")
        service = LaunchService()
        service.context.launch_configurations["gripper_config_file"] = str(config)
        if exiting_node == "usb_camera_node":
            monkeypatch.chdir(tmp_path)
            service.context.launch_configurations["enable_usb_camera"] = "true"
        devices = runpy.run_path(str(LAUNCH_FILE))["generate_launch_description"]()
        service.include_launch_description(LaunchDescription([
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=record_shutdown)])),
            TimerAction(period=5.0, actions=[Shutdown(reason="test timeout")]),
            devices,
        ]))
        assert service.run() == 0
        assert reasons[0] == expected
        assert "test timeout" not in reasons
    finally:
        os.close(master)
        os.close(slave)
