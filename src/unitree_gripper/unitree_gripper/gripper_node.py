"""Unitree Dex1-1 串口直控与 ROS 2 归一化夹爪话题控制节点。"""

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
from std_msgs.msg import Float32

from unitree_gripper.control import (
    DEFAULT_SPEED_RAD_S,
    MAX_SPEED_RAD_S,
    GripperControl,
    is_valid_speed_rad_s,
)
from unitree_gripper.serial_session import SerialGripperSession


class Dex1GripperNode(Node):
    """通过本机串口以 50 Hz 控制在线电机，发布真实开度并支持运行时双向调速。"""

    def __init__(
        self,
        session_factory: Optional[Callable[..., SerialGripperSession]] = None,
        clock: Optional[Callable[[], float]] = None,
    ):
        super().__init__("dex1_gripper_node")
        self.declare_parameter("serial_ports", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("network_interface", "")
        self.declare_parameter("cmd_topic_name", "/motion_control/gripper_command")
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
        self._subscription = self.create_subscription(
            Float32,
            str(self.get_parameter("cmd_topic_name").value),
            self._on_command,
            10,
        )
        self._state_publisher = self.create_publisher(
            Float32,
            str(self.get_parameter("state_topic_name").value),
            10,
        )
        self._timer = self.create_timer(self._period, self._control_loop)
        assignments = ", ".join(
            f"{side}={port}" for side, port in sorted(self._session.port_assignments.items())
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

    def _on_command(self, message: Float32) -> None:
        """忽略越界及 NaN/Inf 指令，保持最后一个有效目标。"""
        if not self._controller.set_target(float(message.data)):
            self.get_logger().warn("忽略非法夹爪开度，要求有限值且位于 [0, 1]")

    def _apply_feedback(self, feedback_by_side, port_errors, now: float) -> bool:
        """将已读取的反馈快照同步到控制器；遇到致命串口错误时返回 False。"""
        for side, fb in feedback_by_side.items():
            if fb.valid:
                self._controller.update_feedback(side, fb.position, min(fb.timestamp_s, now))
                if not self._controller._fresh(side, now):
                    self._session.clear_target(side)
            else:
                self._controller.invalidate_feedback(side)
                self._session.clear_target(side)
                if fb.fault_reason and now - self._last_error_log > 2.0:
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
            self._session.set_target(side, position)

        ratio = self._controller.current_ratio(now)
        if ratio is not None:
            self._state_publisher.publish(Float32(data=float(ratio)))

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
