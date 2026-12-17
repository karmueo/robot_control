"""Unitree Dex1-1 串口直控与 ROS 2 归一化夹爪话题控制节点。"""

from functools import partial
import math
import signal
import time
from typing import Callable, Optional

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rm_ros_interfaces.msg import Dex1Opening
from std_msgs.msg import Float32

from unitree_gripper.control import (
    DEFAULT_SPEED_RAD_S,
    MAX_SPEED_RAD_S,
    GripperControl,
    is_valid_speed_rad_s,
)
from unitree_gripper.serial_session import (
    DEFAULT_LEFT_MOTOR_ID,
    DEFAULT_RIGHT_MOTOR_ID,
    SerialGripperSession,
)

TARGET_TOPIC = "/motion_control/gripper_target"
FEEDBACK_TOPIC = "/motion_control/gripper_feedback"
LEFT_COMMAND_TOPIC = "/motion_control/left_gripper_command"
LEFT_STATE_TOPIC = "/motion_control/left_gripper_state"
RIGHT_COMMAND_TOPIC = "/motion_control/right_gripper_command"
RIGHT_STATE_TOPIC = "/motion_control/right_gripper_state"


class Dex1GripperNode(Node):
    """通过本机串口以 50 Hz 控制在线电机，发布真实开度并支持运行时双向调速。"""

    def __init__(
        self,
        session_factory: Optional[Callable[..., SerialGripperSession]] = None,
        clock: Optional[Callable[[], float]] = None,
    ) -> None:
        """按启动参数绑定左右电机，只有已探测到的侧别才创建专用话题。"""
        super().__init__("dex1_gripper_node")
        # 运行时改变映射会使在途命令指向另一台电机，必须重启才能切换。
        right_motor_id = self.declare_parameter(
            "right_motor_id", DEFAULT_RIGHT_MOTOR_ID, descriptor=ParameterDescriptor(read_only=True)
        ).value
        left_motor_id = self.declare_parameter(
            "left_motor_id", DEFAULT_LEFT_MOTOR_ID, descriptor=ParameterDescriptor(read_only=True)
        ).value
        self.declare_parameter("serial_ports", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("network_interface", "")
        self.declare_parameter("cmd_topic_name", "/motion_control/gripper_command")
        legacy_enabled = self.declare_parameter(
            "enable_legacy_command", False, descriptor=ParameterDescriptor(read_only=True)
        ).value
        self.declare_parameter("state_topic_name", "/motion_control/gripper_state")
        self.declare_parameter("pos_close_rad", 0.02)
        self.declare_parameter("pos_open_rad", 5.0)
        self.declare_parameter("kp", 5.0)
        self.declare_parameter("kd", 0.05)
        self.declare_parameter(
            "max_speed_rad_s",
            DEFAULT_SPEED_RAD_S,
            descriptor=ParameterDescriptor(dynamic_typing=True),
        )
        self.declare_parameter("max_hold_error_rad", 0.30)
        self.declare_parameter("feedback_timeout_s", 0.5)
        self.declare_parameter("control_rate_hz", 50.0)

        try:
            serial_ports_param = self.get_parameter("serial_ports").value
        except ParameterUninitializedException:
            # ROS 2 Humble YAML 解析器会将空列表 `serial_ports: []` 视为 NOT_SET，等价于自动发现。
            serial_ports_param = []
        serial_ports = list(serial_ports_param) if serial_ports_param is not None else []
        deprecated_nic = str(self.get_parameter("network_interface").value or "").strip()
        if deprecated_nic:
            self.get_logger().warn(
                f"参数 network_interface={deprecated_nic!r} 已弃用，夹爪现已直接通过串口控制；"
                "请改用 serial_ports 配置串口。"
            )

        rate = float(self.get_parameter("control_rate_hz").value)
        kp = float(self.get_parameter("kp").value)
        kd = float(self.get_parameter("kd").value)
        if not all(math.isfinite(value) for value in (rate, kp, kd)):
            raise ValueError("控制频率及增益必须是有限数值")
        if rate <= 0 or kp < 0 or kd < 0:
            raise ValueError("控制频率必须大于零，增益不能为负")

        self._period = 1.0 / rate
        self._kp = kp
        self._kd = kd
        self._feedback_timeout_s = float(self.get_parameter("feedback_timeout_s").value)
        self._monotonic_clock = clock or time.monotonic
        self._last_error_log = 0.0
        self._session = None
        self._feedback_epochs = {}

        cmd_topic = str(self.get_parameter("cmd_topic_name").value)
        state_topic = str(self.get_parameter("state_topic_name").value)
        topics = [
            TARGET_TOPIC, LEFT_COMMAND_TOPIC, RIGHT_COMMAND_TOPIC,
            state_topic, FEEDBACK_TOPIC, LEFT_STATE_TOPIC, RIGHT_STATE_TOPIC,
        ]
        if legacy_enabled:
            topics.append(cmd_topic)
        if len({self.resolve_topic_name(topic) for topic in topics}) != len(topics):
            raise ValueError("夹爪共用、左右侧和兼容话题必须使用不同名称")

        raw_speed = self.get_parameter("max_speed_rad_s").value
        self._controller = GripperControl(
            sides=("left", "right"),
            pos_close=float(self.get_parameter("pos_close_rad").value),
            pos_open=float(self.get_parameter("pos_open_rad").value),
            max_speed_rad_s=raw_speed,
            max_hold_error_rad=float(self.get_parameter("max_hold_error_rad").value),
            feedback_timeout_s=self._feedback_timeout_s,
            target_ratio=None,
        )

        factory = session_factory or SerialGripperSession
        self._session = factory(
            serial_ports=serial_ports,
            right_motor_id=right_motor_id,
            left_motor_id=left_motor_id,
            kp=kp,
            kd=kd,
            feedback_timeout_s=self._feedback_timeout_s,
        )
        self._controller.sides = self._session.online_sides

        # 立即用启动探测到的初始实测位置同步控制器，在首条目标前仅采集反馈。
        feedback_by_side, port_errors = self._session.read_feedback()
        self._last_tick = self._monotonic_clock()
        self._apply_feedback(feedback_by_side, port_errors, self._last_tick)

        self.add_on_set_parameters_callback(self._on_set_parameters)
        if legacy_enabled:
            self.get_logger().warn("已启用 Float32 兼容命令，无法校验断线前发送的延迟消息")
            self.create_subscription(Float32, cmd_topic, self._on_command, 1)
        self._state_publisher = self.create_publisher(
            Float32,
            state_topic,
            10,
        )
        self.create_subscription(Dex1Opening, TARGET_TOPIC, partial(self._on_scoped_command, None), 1)
        self._feedback_publisher = self.create_publisher(Dex1Opening, FEEDBACK_TOPIC, 10)
        self._side_publishers = {}
        for side, command, state in (
            ("left", LEFT_COMMAND_TOPIC, LEFT_STATE_TOPIC),
            ("right", RIGHT_COMMAND_TOPIC, RIGHT_STATE_TOPIC),
        ):
            if side in self._controller.sides:
                self.create_subscription(Dex1Opening, command, partial(self._on_scoped_command, side), 1)
                self._side_publishers[side] = self.create_publisher(Dex1Opening, state, 10)
        self._timer = self.create_timer(self._period, self._control_loop)
        motor_ids = {"left": left_motor_id, "right": right_motor_id}
        assignments = ", ".join(
            f"{side}={port} (ID {motor_ids[side]})"
            for side, port in sorted(self._session.port_assignments.items())
        )
        self.get_logger().info(
            f"夹爪串口直控已就绪（{assignments}，初始速度上限 {self._controller.max_speed_rad_s} rad/s），"
            "等待第一条开度命令"
        )

    def _on_set_parameters(self, parameters) -> SetParametersResult:
        """运行时校验并更新双向共用的目标角速度上限。"""
        pending_speed = None
        for parameter in parameters:
            if parameter.name == "max_speed_rad_s":
                value = parameter.value
                if not is_valid_speed_rad_s(value):
                    return SetParametersResult(
                        successful=False,
                        reason=(
                            f"max_speed_rad_s 必须是 (0, {MAX_SPEED_RAD_S}] rad/s "
                            "范围内的有限数值"
                        ),
                    )
                pending_speed = float(value)
        if pending_speed is not None:
            self._controller.set_max_speed(pending_speed)
            self.get_logger().info(f"夹爪双向速度上限已更新为 {pending_speed} rad/s")
        return SetParametersResult(successful=True)

    def _on_scoped_command(self, side: Optional[str], message: Dex1Opening) -> None:
        self._apply_target(message.opening, side, (message.left_feedback_epoch, message.right_feedback_epoch))

    def _on_command(self, message: Float32) -> None:
        self._apply_target(message.data, None, None)

    def _apply_target(self, ratio, side, epochs):
        """接收命令时核对串口反馈，避免为失联侧排队。"""
        if not 0.0 <= ratio <= 1.0:
            self.get_logger().warn("忽略非法夹爪开度，要求有限值且位于 [0, 1]")
            return
        if self._session is None:
            return
        feedback, port_errors = self._session.read_feedback()
        now = self._monotonic_clock()
        if not self._apply_feedback(feedback, port_errors, now):
            return
        if epochs is not None and (not any(epochs) or epochs != self._current_epochs(now, side)):
            return
        self._controller.set_target(ratio, side=side, now=now)

    def _current_epochs(self, now, side):
        return tuple(
            self._feedback_epochs[motor]
            if side in (None, motor) and self._controller.has_fresh_feedback(motor, now) else 0
            for motor in ("left", "right")
        )

    def _opening_message(self, ratio, now, side=None):
        left, right = self._current_epochs(now, side)
        return Dex1Opening(opening=float(ratio), left_feedback_epoch=left, right_feedback_epoch=right)

    def _apply_feedback(self, feedback_by_side, port_errors, now: float) -> bool:
        """将已读取的反馈快照同步到控制器；遇到致命串口错误时返回 False。"""
        for side in self._controller.sides:
            fb = feedback_by_side.get(side)
            if fb is not None and fb.valid and fb.epoch > 0:
                if self._feedback_epochs.get(side) != fb.epoch:
                    self._controller.invalidate_feedback(side)
                self._feedback_epochs[side] = fb.epoch
                if self._controller.update_feedback(side, fb.position, fb.timestamp_s, now=now):
                    continue
            self._controller.invalidate_feedback(side)
            self._session.clear_target(side)
            if fb is not None and fb.fault_reason and now - self._last_error_log > 2.0:
                self.get_logger().error(f"{side} 侧电机反馈异常: {fb.fault_reason}")
                self._last_error_log = now

        if port_errors:
            for err in port_errors:
                self.get_logger().error(f"夹爪串口读写错误，即将结束会话: {err}")
            return False
        return True

    def _control_loop(self) -> None:
        """读取真实反馈、限速下发并发布当前开度。"""
        if self._session is None:
            return
        # 先读取快照再采集当前时钟，保证快照时间戳不晚于 now。
        feedback_by_side, port_errors = self._session.read_feedback()
        now = self._monotonic_clock()
        dt = min(max(now - self._last_tick, 1e-6), self._period)
        self._last_tick = now

        if not self._apply_feedback(feedback_by_side, port_errors, now):
            self._timer.cancel()
            self._close_session_and_report()
            rclpy.try_shutdown()
            return

        for side, position in self._controller.next_commands(now, dt).items():
            self._session.set_target(side, position, feedback_epoch=self._feedback_epochs[side])

        ratio = self._controller.current_ratio(now)
        if ratio is not None:
            self._state_publisher.publish(Float32(data=float(ratio)))
            self._feedback_publisher.publish(self._opening_message(ratio, now))
        for side, publisher in self._side_publishers.items():
            side_ratio = self._controller.current_ratio(now, side=side)
            if side_ratio is not None:
                publisher.publish(self._opening_message(side_ratio, now, side=side))

    def _close_session_and_report(self) -> None:
        """关闭串口会话并报告任何未能确认制动的电机及原因。"""
        if self._session is None:
            return
        unconfirmed = self._session.close()
        for side, reason in sorted(unconfirmed.items()):
            self.get_logger().error(
                f"退出时未能确认 {side} 侧电机制动: {reason}"
            )
        self._session = None

    def destroy_node(self):
        """先制动并释放串口会话，再销毁 ROS 节点。"""
        self._close_session_and_report()
        return super().destroy_node()


def main(args=None):
    """运行夹爪控制节点并在退出或收到信号时制动释放串口。"""
    rclpy.init(args=args)
    node = None
    previous_sigint = signal.getsignal(signal.SIGINT)
    previous_sigterm = None

    def _handle_sigterm(_signum, _frame):
        raise SystemExit(0)

    try:
        previous_sigterm = signal.signal(signal.SIGTERM, _handle_sigterm)
        node = Dex1GripperNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if previous_sigterm is not None:
                signal.signal(signal.SIGTERM, previous_sigterm)
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
        finally:
            signal.signal(signal.SIGINT, previous_sigint)


if __name__ == "__main__":
    main()
