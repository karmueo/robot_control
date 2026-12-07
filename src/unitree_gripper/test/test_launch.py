"""验证串口直控夹爪 launch、旧服务冲突检查、串口配置及旧网卡迁移提示。"""

import importlib.util
import logging
import os
from pathlib import Path
import pty
import subprocess

import pytest
from launch import LaunchContext
from launch.actions import ExecuteProcess, LogInfo
from launch.utilities import perform_substitutions, visit_all_entities_and_collect_futures
from launch_ros.actions import Node


PKG_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PKG_ROOT / "launch" / "gripper.launch.py"
RUN_SCRIPT = PKG_ROOT / "run_gripper.sh"


def _load_launch_module():
    """按文件路径加载 ROS 2 launch 文件。"""
    spec = importlib.util.spec_from_file_location("unitree_gripper_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_configured_serial_ports_reads_default_and_explicit_yaml(tmp_path):
    """支持空列表自动发现与显式串口列表，拒绝非法类型或空项。"""
    module = _load_launch_module()
    default_cfg = PKG_ROOT / "config" / "gripper.yaml"
    assert module._configured_serial_ports(default_cfg) == []

    explicit_cfg = tmp_path / "explicit.yaml"
    explicit_cfg.write_text(
        "dex1_gripper_node:\n  ros__parameters:\n"
        "    serial_ports:\n      - /dev/ttyUSB0\n      - /dev/serial/by-id/left\n",
        encoding="utf-8",
    )
    assert module._configured_serial_ports(explicit_cfg) == [
        "/dev/ttyUSB0",
        "/dev/serial/by-id/left",
    ]

    bad_cfg = tmp_path / "bad.yaml"
    bad_cfg.write_text(
        "dex1_gripper_node:\n  ros__parameters:\n    serial_ports: /dev/ttyUSB0\n",
        encoding="utf-8",
    )
    with pytest.raises(RuntimeError, match="serial_ports"):
        module._configured_serial_ports(bad_cfg)


def test_serial_validation_requires_accessible_character_device(tmp_path, monkeypatch):
    """启动前拒绝没有设备或当前用户不可读写的串口。"""
    module = _load_launch_module()
    with pytest.raises(RuntimeError, match="未发现"):
        module._validate_serial_ports((), tmp_path)
    port = tmp_path / "ttyUSB0"
    port.touch()
    monkeypatch.setattr(Path, "is_char_device", lambda self: self == port)
    monkeypatch.setattr(module.os, "access", lambda path, mode: False)
    with pytest.raises(RuntimeError, match="无权读写"):
        module._validate_serial_ports((), tmp_path)
    monkeypatch.setattr(module.os, "access", lambda path, mode: True)
    module._validate_serial_ports((), tmp_path)

    # 显式指定串口时，不存在或不可写应直接报错
    with pytest.raises(RuntimeError, match="不存在"):
        module._validate_serial_ports([str(tmp_path / "missing_tty")])


def test_serial_validation_accepts_one_accessible_port(tmp_path, monkeypatch):
    """无关串口不可访问时，不应阻塞可读写的夹爪串口。"""
    module = _load_launch_module()
    gripper = tmp_path / "ttyUSB0"
    unrelated = tmp_path / "ttyACM0"
    gripper.touch()
    unrelated.touch()
    monkeypatch.setattr(
        Path, "is_char_device", lambda self: self in (gripper, unrelated)
    )
    monkeypatch.setattr(
        module.os, "access", lambda path, mode: path == gripper
    )
    module._validate_serial_ports((), tmp_path)


@pytest.mark.parametrize("deleted", [False, True])
def test_duplicate_server_is_rejected(tmp_path, deleted):
    """识别仍在运行的旧厂商服务端（含升级后 deleted 进程）。"""
    module = _load_launch_module()
    process = tmp_path / "1234"
    process.mkdir()
    suffix = " (deleted)" if deleted else ""
    (process / "exe").symlink_to("/other/install/dex1_1_gripper_server" + suffix)
    with pytest.raises(RuntimeError, match="PID 1234"):
        module._validate_no_running_server(tmp_path)


def test_unrelated_and_exited_processes_are_ignored(tmp_path):
    """普通进程和扫描期间退出的进程不阻塞启动。"""
    module = _load_launch_module()
    (tmp_path / "1234").mkdir()
    (tmp_path / "1234" / "exe").symlink_to("/usr/bin/python3")
    (tmp_path / "5678").mkdir()
    (tmp_path / "self").mkdir()
    module._validate_no_running_server(tmp_path)


def test_launch_only_starts_direct_node_accepts_serial_and_deprecated_nic(
    tmp_path, monkeypatch, caplog,
):
    """launch 只创建直控节点，接收串口配置，并在传入旧网卡参数时提示迁移。"""
    module = _load_launch_module()
    m_fd, s_fd = pty.openpty()
    pty_path = os.ttyname(s_fd)
    try:
        config = tmp_path / "serial_gripper.yaml"
        config.write_text(
            "dex1_gripper_node:\n  ros__parameters:\n"
            f"    serial_ports: [{pty_path}]\n"
            "    max_speed_rad_s: 3.0\n",
            encoding="utf-8",
        )
        monkeypatch.setattr(module, "_validate_no_running_server", lambda *_: None)

        captured_cmds = []

        def intercept_exec(action, context):
            captured_cmds.append([perform_substitutions(context, a) for a in action.cmd])
            return None

        monkeypatch.setattr(ExecuteProcess, "execute", intercept_exec)
        context = LaunchContext()
        context.launch_configurations.update(
            config_file=str(config),
            network_interface="nonexistent_nic0",
        )
        description = module.generate_launch_description()
        # ROS launch 的日志默认不向根 logger 传播，让 caplog 在本用例中接收记录。
        logger = module.launch.logging.get_logger("unitree_gripper.launch")
        monkeypatch.setattr(logger, "propagate", True)
        entities = module._launch_gripper(context)

        nodes = [e for e in entities if isinstance(e, Node)]
        assert len(nodes) == 1
        assert all(
            not (isinstance(e, ExecuteProcess) and not isinstance(e, Node))
            for e in entities
        )
        log_actions = [e for e in entities if isinstance(e, LogInfo)]
        assert any("已弃用" in perform_substitutions(context, a.msg) for a in log_actions)
        assert any(
            record.name == logger.name and record.levelno == logging.WARNING
            and "network_interface='nonexistent_nic0' 已弃用" in record.getMessage()
            for record in caplog.records
        )

        visit_all_entities_and_collect_futures(description, context)
        assert len(captured_cmds) == 1
        cmd = captured_cmds[0]
        assert Path(cmd[0]).name == "gripper_node"
        assert "dex1_1_gripper_server" not in " ".join(cmd)
        assert cmd[cmd.index("--params-file") + 1] == str(config.resolve())
    finally:
        os.close(s_fd)
        os.close(m_fd)


def test_run_gripper_script_deprecated_n_warns_and_passes_config(tmp_path):
    """run_gripper.sh -n 不校验网卡存在性，输出迁移提示并传入 config_file 启动。"""
    stub_bin = tmp_path / "bin"
    stub_bin.mkdir()
    capture_file = tmp_path / "ros2_args.txt"
    ros2_stub = stub_bin / "ros2"
    ros2_stub.write_text(
        "#!/usr/bin/env bash\n"
        'if [[ "${1:-}" == "pkg" && "${2:-}" == "prefix" ]]; then\n'
        f'  echo "{PKG_ROOT.parents[1] / "install" / "unitree_gripper"}"\n'
        "  exit 0\n"
        "fi\n"
        f'printf "%s\\n" "$@" > "{capture_file}"\n',
        encoding="utf-8",
    )
    ros2_stub.chmod(0o755)

    custom_cfg = tmp_path / "custom.yaml"
    custom_cfg.write_text("dex1_gripper_node:\n  ros__parameters:\n    serial_ports: []\n")

    env = dict(os.environ, PATH=f"{stub_bin}:{os.environ.get('PATH', '')}")
    env.pop("CYCLONEDDS_HOME", None)
    result = subprocess.run(
        ["bash", str(RUN_SCRIPT), "-c", str(custom_cfg), "-n", "missing_eth9"],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "已弃用" in result.stderr
    args = capture_file.read_text(encoding="utf-8").splitlines()
    assert args[:3] == ["launch", "unitree_gripper", "gripper.launch.py"]
    assert f"config_file:={custom_cfg.resolve()}" in args
    assert "network_interface:=missing_eth9" in args
