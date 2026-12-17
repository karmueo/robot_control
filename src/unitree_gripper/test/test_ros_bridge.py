"""隔离 ROS 域并注入模拟串口传输，验证话题闭环、失联恢复与运行时调速。"""

import math
import os
from pathlib import Path
import pty
import threading
import time
from unittest.mock import patch

import pytest
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rm_ros_interfaces.msg import Dex1Opening
from std_msgs.msg import Float32

from unitree_gripper.control import ratio_to_rad
import unitree_gripper.gripper_node as gripper_node
from unitree_gripper.serial_session import SerialGripperSession


class SimMotor:
    """模拟单个 M4010 电机。"""

    def __init__(self, motor_id: int, output_q: float, gear_ratio: float = 25.0):
        self.motor_id = motor_id
        self.gear_ratio = gear_ratio
        self.rotor_q = output_q * gear_ratio
        self.mode = 0
        self.merror = 0
        self.online = True
        self.brake_fail = False


class SimBusTransport:
    """可注入到 SerialGripperSession 的模拟串口总线。"""

    def __init__(self, port_name: str, motors: dict[int, SimMotor], gear_ratio: float = 25.0):
        self.port_name = port_name
        self.motors = motors
        self.gear_ratio = gear_ratio
        self.brake_mode = 0
        self.foc_mode = 1
        self.records = []
        self.closed = False
        self._lock = threading.Lock()

    def exchange(self, motor_id, mode, rotor_q, rotor_dq, rotor_tau, rotor_kp, rotor_kd, timeout):
        with self._lock:
            self.records.append((motor_id, mode, rotor_q, rotor_kp, rotor_kd))
            motor = self.motors.get(motor_id)
            if motor is None or not motor.online:
                return (False, 0, 0, 0.0, 0.0, 0.0, 0)
            if motor.brake_fail and mode == self.brake_mode:
                return (False, motor_id, motor.mode, motor.rotor_q, 0.0, 0.0, 0)
            if mode == self.brake_mode:
                motor.mode = self.brake_mode
            elif mode == self.foc_mode:
                motor.mode = self.foc_mode
                if rotor_kp > 0.0:
                    # 模拟电机紧密跟踪下发目标
                    motor.rotor_q = rotor_q
            return (True, motor_id, motor.mode, float(motor.rotor_q), 0.0, 0.0, int(motor.merror))

    def close(self):
        self.closed = True


def _create_pty():
    master_fd, slave_fd = pty.openpty()
    return master_fd, slave_fd, os.ttyname(slave_fd)


def _close_pty(master_fd, slave_fd):
    for fd in (slave_fd, master_fd):
        try:
            os.close(fd)
        except OSError:
            pass


def _spin_until(nodes, predicate, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=0.01)
        if predicate():
            return True
    return predicate()


def _set_speed_param(caller_node: Node, target_nodes, speed_value):
    client = caller_node.create_client(SetParameters, "/dex1_gripper_node/set_parameters")
    assert client.wait_for_service(timeout_sec=2.0)
    param = Parameter(name="max_speed_rad_s")
    if isinstance(speed_value, int) and not isinstance(speed_value, bool):
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_INTEGER, integer_value=speed_value
        )
    else:
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(speed_value)
        )
    req = SetParameters.Request(parameters=[param])
    future = client.call_async(req)
    assert _spin_until(target_nodes, future.done, timeout_s=2.0)
    return future.result().results[0]


def _get_speed_param(caller_node: Node, target_nodes):
    client = caller_node.create_client(GetParameters, "/dex1_gripper_node/get_parameters")
    assert client.wait_for_service(timeout_sec=2.0)
    future = client.call_async(GetParameters.Request(names=["max_speed_rad_s"]))
    assert _spin_until(target_nodes, future.done, timeout_s=2.0)
    return future.result().values[0].double_value


@pytest.mark.parametrize("right_id", [0, 1], ids=["default", "swapped"])
def test_dual_side_topics_disconnect_recovery_and_resync(tmp_path: Path, right_id: int) -> None:
    """验证两种 ID 映射下的命令路由、实测开度、单侧失联及恢复后的代次隔离。"""
    m_fd, s_fd, pty_path = _create_pty()
    left_q = ratio_to_rad(0.2, 0.02, 5.0)
    right_q = ratio_to_rad(0.6, 0.02, 5.0)
    left_id = 1 - right_id
    left_motor = SimMotor(left_id, left_q)
    right_motor = SimMotor(right_id, right_q)
    transport = SimBusTransport(pty_path, {right_id: right_motor, left_id: left_motor})

    def session_factory(**kwargs):
        return SerialGripperSession(
            serial_ports=[pty_path],
            right_motor_id=kwargs["right_motor_id"],
            left_motor_id=kwargs["left_motor_id"],
            kp=kwargs["kp"],
            kd=kwargs["kd"],
            feedback_timeout_s=0.12,
            period_s=0.002,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport,
            wake_sleep_us=0,
        )

    args = ["--ros-args", "-p", "right_motor_id:=1", "-p", "left_motor_id:=0"] if right_id else []
    rclpy.init(args=args, domain_id=214)
    bridge = None
    probe = None
    try:
        bridge = gripper_node.Dex1GripperNode(session_factory=session_factory)
        probe = Node("gripper_test_probe")
        states = []
        aggregate_states = []
        left_states = []
        probe.create_subscription(Dex1Opening, gripper_node.LEFT_STATE_TOPIC, left_states.append, 10)
        left_pub = probe.create_publisher(Dex1Opening, gripper_node.LEFT_COMMAND_TOPIC, 10)
        right_states = []
        probe.create_subscription(
            Float32, "/motion_control/gripper_state", lambda msg: states.append(msg.data), 10
        )
        probe.create_subscription(Dex1Opening, gripper_node.FEEDBACK_TOPIC, aggregate_states.append, 10)
        probe.create_subscription(Dex1Opening, gripper_node.RIGHT_STATE_TOPIC, right_states.append, 10)
        assert not bridge.get_subscriptions_info_by_topic("/motion_control/gripper_command")
        target_pub = probe.create_publisher(Dex1Opening, gripper_node.TARGET_TOPIC, 10)
        right_pub = probe.create_publisher(Dex1Opening, gripper_node.RIGHT_COMMAND_TOPIC, 10)

        # 首条命令前：发布双侧平均开度 0.4，不发送任何 FOC 运动命令
        assert _spin_until([bridge, probe], lambda: len(states) >= 2 and left_states and right_states and aggregate_states)
        assert states[-1] == pytest.approx(0.4, abs=1e-3)
        assert right_states[-1].opening == pytest.approx(0.6, abs=1e-3)
        assert not [r for r in transport.records if r[1] == 1 and r[3] > 0.0]
        assert right_states[-1].left_feedback_epoch == 0
        assert left_states[-1].opening == pytest.approx(0.2, abs=1e-3)
        assert left_states[-1].right_feedback_epoch == 0
        assert left_states[-1].left_feedback_epoch > 0
        previous_right_epoch = right_states[-1].right_feedback_epoch
        right_pub.publish(Dex1Opening(opening=0.75, right_feedback_epoch=previous_right_epoch))
        assert _spin_until([bridge, probe], lambda: right_states[-1].opening > 0.61)
        assert not [r for r in transport.records if r[0] == left_id and r[1] == 1 and r[3] > 0.0]

        left_pub.publish(Dex1Opening(opening=0.4, left_feedback_epoch=left_states[-1].left_feedback_epoch))
        assert _spin_until([bridge, probe], lambda: left_states[-1].opening > 0.21)
        assert bridge._controller.targets == pytest.approx({"left": 0.4, "right": 0.75})

        # 发送开度 0.8：指令从各自实测位置开始（left=left_q, right=right_q）
        both = aggregate_states[-1]
        target_pub.publish(Dex1Opening(opening=0.8, left_feedback_epoch=both.left_feedback_epoch,
                                       right_feedback_epoch=both.right_feedback_epoch))
        assert _spin_until(
            [bridge, probe],
            lambda: bridge._controller.targets == pytest.approx({"left": 0.8, "right": 0.8}),
        )
        first_left_foc = next(
            r for r in transport.records if r[0] == left_id and r[1] == 1 and r[3] > 0.0
        )
        assert first_left_foc[2] == pytest.approx(left_q * 25.0, abs=1e-3)

        # 非法开度被忽略，两侧目标保持在 0.8。
        target_pub.publish(Dex1Opening(opening=float("nan"), left_feedback_epoch=both.left_feedback_epoch,
                                       right_feedback_epoch=both.right_feedback_epoch))
        for _ in range(5):
            rclpy.spin_once(bridge, timeout_sec=0.01)
        assert bridge._controller.targets == pytest.approx({"left": 0.8, "right": 0.8})

        # 右侧超时后只保留左侧反馈，且右侧不再收到新目标
        right_motor.online = False
        assert _spin_until(
            [bridge, probe],
            lambda: not bridge._controller.has_fresh_feedback("right", bridge._monotonic_clock()),
            timeout_s=1.0,
        )
        right_foc_mark = len(transport.records)
        states.clear()
        assert _spin_until(
            [bridge, probe],
            lambda: len(states) >= 1
            and abs(states[-1] - ((left_motor.rotor_q / 25.0 - 0.02) / (5.0 - 0.02))) < 0.05,
            timeout_s=1.0,
        )
        assert not [r for r in transport.records[right_foc_mark:] if r[0] == right_id and r[1] == 1]
        right_pub.publish(Dex1Opening(opening=1.0, right_feedback_epoch=previous_right_epoch))
        for _ in range(5):
            rclpy.spin_once(bridge, timeout_sec=0.02)
        assert "right" not in bridge._controller.targets

        # 全部失联后停止发布状态
        left_motor.online = False
        assert _spin_until(
            [bridge, probe],
            lambda: bridge._controller.current_ratio(bridge._monotonic_clock()) is None,
            timeout_s=1.0,
        )
        with patch.object(bridge._state_publisher, "publish", wraps=bridge._state_publisher.publish) as publish:
            for _ in range(8):
                rclpy.spin_once(bridge, timeout_sec=0.015)
                rclpy.spin_once(probe, timeout_sec=0.015)
            publish.assert_not_called()
        states.clear()

        # 左侧恢复后继续发布实测开度，等待新目标。
        new_left_q = ratio_to_rad(0.5, 0.02, 5.0)
        left_motor.rotor_q = new_left_q * 25.0
        left_motor.online = True
        assert _spin_until([bridge, probe], lambda: len(states) >= 1, timeout_s=1.0)
        assert states[-1] == pytest.approx(0.5, abs=0.05)
        assert bridge._controller.cmd_q["left"] == pytest.approx(new_left_q, abs=0.2)
        assert not bridge._controller.targets

        right_states.clear()
        right_motor.online = True
        assert _spin_until([bridge, probe], lambda: right_states)
        recovered_epoch = right_states[-1].right_feedback_epoch
        assert recovered_epoch != previous_right_epoch
        right_foc_mark = len(transport.records)
        bridge._session.set_target("right", 5.0, feedback_epoch=previous_right_epoch)
        right_pub.publish(Dex1Opening(opening=1.0, right_feedback_epoch=previous_right_epoch))
        for _ in range(8):
            rclpy.spin_once(bridge, timeout_sec=0.02)
        assert not [r for r in transport.records[right_foc_mark:] if r[0] == right_id and r[1] == 1 and r[3] > 0.0]
        right_pub.publish(Dex1Opening(opening=1.0, right_feedback_epoch=recovered_epoch))
        assert _spin_until(
            [bridge, probe],
            lambda: any(r[0] == right_id and r[1] == 1 and r[3] > 0.0 for r in transport.records[right_foc_mark:]),
        )

        # 暂停 ROS 回调，让串口线程独立完成目标超时和制动。
        right_pub.publish(Dex1Opening(opening=0.0, right_feedback_epoch=recovered_epoch))
        def braked_with_new_epoch():
            fb = bridge._session.read_feedback()[0]["right"]
            return fb.valid and fb.mode == 0 and fb.epoch != recovered_epoch

        assert _spin_until([probe], braked_with_new_epoch, timeout_s=1.0)
        mark = len(transport.records)
        right_states.clear()
        assert _spin_until(
            [bridge, probe],
            lambda: right_states and right_states[-1].right_feedback_epoch != recovered_epoch,
        )
        assert "right" not in bridge._controller.targets
        assert not any(r[0] == right_id and r[1] == 1 for r in transport.records[mark:])
    finally:
        if probe is not None:
            probe.destroy_node()
        if bridge is not None:
            bridge.destroy_node()
        rclpy.shutdown()
        _close_pty(m_fd, s_fd)


def test_runtime_speed_parameter_and_startup_validation(tmp_path):
    """验证默认值 6.0、运动中 6.0->1.0、首条目标前调速、上界 27.0 及非法启动/运行更新拦截。"""
    m_fd, s_fd, pty_path = _create_pty()
    motor = SimMotor(1, output_q=1.0)
    transport = SimBusTransport(pty_path, {1: motor})

    def session_factory(**kwargs):
        return SerialGripperSession(
            serial_ports=[pty_path],
            kp=kwargs["kp"],
            kd=kwargs["kd"],
            feedback_timeout_s=0.5,
            period_s=0.002,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport,
            wake_sleep_us=0,
        )

    rclpy.init(domain_id=215)
    try:
        # 1. 非法启动值应在打开串口前报错
        for bad_speed in (0.0, -1.0, 27.5, math.nan, math.inf):
            opened = []

            def fail_if_called(**_kw):
                opened.append(True)
                return session_factory(**_kw)

            bridge_bad = None
            try:
                rclpy.try_shutdown()
                rclpy.init(
                    args=["--ros-args", "-p", f"max_speed_rad_s:={bad_speed}"],
                    domain_id=215,
                )
                with pytest.raises(ValueError):
                    bridge_bad = gripper_node.Dex1GripperNode(session_factory=fail_if_called)
                assert not opened
            finally:
                if bridge_bad is not None:
                    bridge_bad.destroy_node()

        rclpy.try_shutdown()
        rclpy.init(args=["--ros-args", "-p", "enable_legacy_command:=true"], domain_id=215)

        bridge = gripper_node.Dex1GripperNode(session_factory=session_factory)
        caller = Node("speed_param_client")
        try:
            legacy = [s for s in bridge.subscriptions if s.topic_name == "/motion_control/gripper_command"]
            assert len(legacy) == 1 and legacy[0].qos_profile.depth == 1
            # 默认值为 6.0 rad/s
            assert _get_speed_param(caller, [bridge, caller]) == pytest.approx(6.0)

            # 首次目标前只调速：成功更新，但夹爪保持静止（无 FOC 运动帧）
            res_pre = _set_speed_param(caller, [bridge, caller], 2.0)
            assert res_pre.successful
            assert bridge._controller.max_speed_rad_s == pytest.approx(2.0)
            assert not bridge._controller.targets
            for _ in range(5):
                rclpy.spin_once(bridge, timeout_sec=0.02)
            assert not [r for r in transport.records if r[1] == 1 and r[3] > 0.0]

            # 恢复 6.0 后发出开度目标 1.0，在运动过程中降速 6.0 -> 1.0
            assert _set_speed_param(caller, [bridge, caller], 6.0).successful
            cmd_pub = caller.create_publisher(Float32, "/motion_control/gripper_command", 10)
            cmd_pub.publish(Float32(data=1.0))
            assert _spin_until(
                [bridge, caller],
                lambda: bridge._controller.targets.get("left") == pytest.approx(1.0)
                and "left" in bridge._controller.cmd_q
                and bridge._controller.cmd_q["left"] > 1.01,
            )

            res_slow = _set_speed_param(caller, [bridge, caller], 1.0)
            assert res_slow.successful
            assert bridge._controller.targets["left"] == pytest.approx(1.0)
            prev_cmd = bridge._controller.cmd_q["left"]
            # 在 20 ms 周期下，下一周期步长最多为 1.0 * 0.02 = 0.02 rad
            bridge._last_tick = bridge._monotonic_clock() - 0.02
            bridge._control_loop()
            next_cmd = bridge._controller.cmd_q["left"]
            assert 0.0 < next_cmd - prev_cmd <= 0.02 + 1e-6

            # 上界 27.0 合法
            assert _set_speed_param(caller, [bridge, caller], 27.0).successful
            assert _get_speed_param(caller, [bridge, caller]) == pytest.approx(27.0)

            # 非法运行时更新被拒绝，且保留上一有效速度和开度目标
            for bad in (0.0, -2.0, 27.1, math.nan, math.inf):
                res_bad = _set_speed_param(caller, [bridge, caller], bad)
                assert not res_bad.successful
                assert bridge._controller.max_speed_rad_s == pytest.approx(27.0)
                assert bridge._controller.targets["left"] == pytest.approx(1.0)
        finally:
            caller.destroy_node()
            bridge.destroy_node()
    finally:
        rclpy.try_shutdown()
        _close_pty(m_fd, s_fd)


def test_deprecated_network_interface_parameter_warns_and_runs(tmp_path):
    """传入已弃用的不存在网卡参数时，节点仍可按串口会话启动。"""
    m_fd, s_fd, pty_path = _create_pty()
    motor = SimMotor(1, output_q=0.5)
    transport = SimBusTransport(pty_path, {1: motor})

    def session_factory(**kwargs):
        return SerialGripperSession(
            serial_ports=[pty_path],
            kp=kwargs["kp"],
            kd=kwargs["kd"],
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport,
            wake_sleep_us=0,
        )

    rclpy.init(args=["--ros-args", "-p", "network_interface:=nonexistent_nic0"], domain_id=216)
    bridge = None
    try:
        bridge = gripper_node.Dex1GripperNode(session_factory=session_factory)
        assert bridge._session.online_sides == ("left",)
        assert not bridge.get_subscriptions_info_by_topic(gripper_node.RIGHT_COMMAND_TOPIC)
        assert not bridge.get_publishers_info_by_topic(gripper_node.RIGHT_STATE_TOPIC)
    finally:
        if bridge is not None:
            bridge.destroy_node()
        rclpy.try_shutdown()
        _close_pty(m_fd, s_fd)


@pytest.mark.parametrize("explicit_port", [False, True], ids=["auto", "explicit"])
def test_yaml_serial_ports_reach_session(tmp_path: Path, explicit_port: bool) -> None:
    """验证单个 ID 1 电机按默认和本机 YAML 注册不同的侧别，启动后禁止改绑。"""
    m_fd, s_fd, pty_path = _create_pty()
    motor = SimMotor(1, output_q=0.5)
    transport = SimBusTransport(pty_path, {1: motor})
    yaml_path = Path(__file__).resolve().parents[1] / "config" / "gripper.yaml"
    expected_ports = [pty_path] if explicit_port else []
    if explicit_port:
        yaml_path = tmp_path / "gripper.yaml"
        yaml_path.write_text(
            f"dex1_gripper_node:\n  ros__parameters:\n    serial_ports: [{pty_path}]\n"
            "    right_motor_id: 1\n    left_motor_id: 0\n"
        )
    captured = {}

    def session_factory(**kwargs):
        captured["serial_ports"] = kwargs.pop("serial_ports")
        return SerialGripperSession(
            serial_ports=[pty_path],
            **kwargs,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport,
            wake_sleep_us=0,
        )

    rclpy.init(args=["--ros-args", "--params-file", str(yaml_path)], domain_id=217)
    bridge = None
    try:
        bridge = gripper_node.Dex1GripperNode(session_factory=session_factory)
        assert captured["serial_ports"] == expected_ports
        side = "right" if explicit_port else "left"
        assert bridge._session.port_assignments == {side: pty_path}
        assert set(bridge._side_publishers) == {side}
        assert set(bridge._session.read_feedback()[0]) == {side}
        for name in ("right_motor_id", "left_motor_id"):
            assert bridge.describe_parameter(name).read_only
    finally:
        if bridge is not None:
            bridge.destroy_node()
        rclpy.try_shutdown()
        _close_pty(m_fd, s_fd)


def test_main_cleans_up_after_external_ros_shutdown(monkeypatch):
    """launch 终止节点时，ROS 已关闭也能无异常清理资源。"""
    destroyed = []

    class FakeNode:
        def destroy_node(self):
            destroyed.append(True)

    def interrupt_spin(_node):
        rclpy.shutdown()
        raise ExternalShutdownException()

    monkeypatch.setattr(gripper_node, "Dex1GripperNode", FakeNode)
    monkeypatch.setattr(gripper_node.rclpy, "spin", interrupt_spin)
    gripper_node.main()
    assert destroyed == [True]
