"""验证串口枚举、别名去重加锁、握手换算、故障处理与退出制动。"""

import math
import os
import pty
import threading
import time
from pathlib import Path

import pytest

from unitree_gripper import _motor_sdk
from unitree_gripper.serial_session import (
    SerialGripperSession,
    resolve_serial_ports,
)


class FakeMotor:
    """模拟单个 M4010 电机的转子侧寄存器与应答行为。"""

    def __init__(self, motor_id: int, output_q: float = 0.0, gear_ratio: float = 25.0):
        self.motor_id = motor_id
        self.gear_ratio = gear_ratio
        self.rotor_q = output_q * gear_ratio
        self.mode = 0
        self.merror = 0
        self.needs_wakeup = False
        self.woke_up = False
        self.stay_in_brake = False
        self.reply_ok = True
        self.override_reply_id = None
        self.override_reply_mode = None
        self.override_reply_q = None
        self.raise_on_exchange = None
        self.brake_fail_forever = False


class FakeBusTransport:
    """可注入的模拟 Motor SDK 串口传输，记录每帧收发内容。"""

    def __init__(self, port_name: str, motors: dict[int, FakeMotor], gear_ratio: float = 25.0):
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
            self.records.append({
                "port": self.port_name,
                "motor_id": motor_id,
                "mode": mode,
                "q": rotor_q,
                "dq": rotor_dq,
                "tau": rotor_tau,
                "kp": rotor_kp,
                "kd": rotor_kd,
                "timeout": timeout,
            })
            motor = self.motors.get(motor_id)
            if motor is None:
                return (False, 0, 0, 0.0, 0.0, 0.0, 0)
            if motor.raise_on_exchange is not None:
                raise RuntimeError(motor.raise_on_exchange)
            if motor.brake_fail_forever and mode == self.brake_mode:
                return (False, motor_id, 0, 0.0, 0.0, 0.0, 0)
            if not motor.reply_ok:
                return (False, motor_id, motor.mode, 0.0, 0.0, 0.0, 0)
            if motor.needs_wakeup and not motor.woke_up:
                if mode == self.foc_mode and rotor_kp == 0.0 and rotor_kd == 0.0 and rotor_tau == 0.0:
                    motor.woke_up = True
                return (False, motor_id, 0, 0.0, 0.0, 0.0, 0)

            if mode == self.brake_mode:
                motor.mode = self.brake_mode
            elif mode == self.foc_mode:
                if not motor.stay_in_brake:
                    motor.mode = self.foc_mode
                    if rotor_kp > 0.0:
                        # 简化的转子跟踪：向命令角度推进
                        motor.rotor_q += 0.5 * (rotor_q - motor.rotor_q)

            reply_id = motor.override_reply_id if motor.override_reply_id is not None else motor_id
            reply_mode = motor.override_reply_mode if motor.override_reply_mode is not None else motor.mode
            reply_q = motor.override_reply_q if motor.override_reply_q is not None else motor.rotor_q
            return (True, reply_id, reply_mode, float(reply_q), 0.0, 0.0, int(motor.merror))

    def close(self):
        self.closed = True


def _create_pty_pair():
    master_fd, slave_fd = pty.openpty()
    slave_path = Path(os.ttyname(slave_fd))
    return master_fd, slave_fd, slave_path


def _close_pty_pair(master_fd, slave_fd):
    for fd in (slave_fd, master_fd):
        try:
            os.close(fd)
        except OSError:
            pass


def _wait_until(predicate, timeout_s=1.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


@pytest.mark.parametrize("right,left", [(1, 1), (0, 0), (-1, 0), (0, 2), (True, 0), (1, 0.0), ("1", 0)])
def test_invalid_motor_mapping_precedes_discovery(monkeypatch, right, left) -> None:
    """无效映射在查找设备前失败，不能探测串口。"""
    def unexpected(*args, **kwargs):
        pytest.fail("无效映射仍开始查找串口")

    monkeypatch.setattr("unitree_gripper.serial_session.resolve_serial_ports", unexpected)
    with pytest.raises(ValueError, match="right_motor_id.*left_motor_id"):
        SerialGripperSession(right_motor_id=right, left_motor_id=left)


def test_second_worker_init_failure_releases_each_port_once(monkeypatch, tmp_path):
    pairs = [_create_pty_pair(), _create_pty_pair()]
    ports = [str(path) for _, _, path in pairs]
    transports = {port: FakeBusTransport(port, {i: FakeMotor(i)}) for i, port in enumerate(ports)}
    released = []
    closed = []

    constructed = []

    class Worker:
        def __init__(self, port, transport, *args):
            if constructed:
                raise RuntimeError("second worker failed")
            constructed.append(port)
            self.transport = transport
            self.fd = args[-1]

        def stop(self):
            self.transport.close()
            _motor_sdk.release_port_lock(self.fd)
            return {}

    for port, transport in transports.items():
        monkeypatch.setattr(transport, "close", lambda port=port: closed.append(port))
    monkeypatch.setattr(_motor_sdk, "acquire_port_lock", lambda port: 100 + ports.index(port))
    monkeypatch.setattr(_motor_sdk, "release_port_lock", released.append)
    monkeypatch.setattr(_motor_sdk, "PortWorker", Worker)
    try:
        with pytest.raises(RuntimeError, match="second worker failed"):
            SerialGripperSession(serial_ports=ports, proc_root=tmp_path / "proc",
                                 transport_factory=transports.__getitem__, wake_sleep_us=0)
        assert sorted(closed) == sorted(ports)
        assert sorted(released) == [100, 101]
    finally:
        for master, slave, _ in pairs:
            _close_pty_pair(master, slave)


def test_auto_discovery_alias_dedup_and_pty_lock_conflict(tmp_path):
    """验证自动发现、设备别名去重、伪终端加锁冲突与失败后句柄释放。"""
    m1, s1, pty1 = _create_pty_pair()
    m2, s2, pty2 = _create_pty_pair()
    try:
        dev_root = tmp_path / "dev"
        dev_root.mkdir()
        (dev_root / "ttyUSB0").symlink_to(pty1)
        (dev_root / "ttyCH343USB0").symlink_to(pty1)  # 同设备别名
        (dev_root / "ttyACM0").symlink_to(pty2)
        alias_usb0 = tmp_path / "by-id-left"
        alias_usb0.symlink_to(pty1)

        # 显式传入同设备的两个别名应去重为一个候选端口
        deduped, explicit = resolve_serial_ports([str(dev_root / "ttyUSB0"), str(alias_usb0)])
        assert explicit is True
        assert len(deduped) == 1

        auto_ports, is_explicit = resolve_serial_ports((), dev_root=dev_root)
        assert is_explicit is False
        assert len(auto_ports) == 2

        transports = {}

        def factory(port_str):
            real = os.path.realpath(port_str)
            if real == os.path.realpath(pty1):
                t = FakeBusTransport(port_str, {1: FakeMotor(1, output_q=0.5)})
            else:
                t = FakeBusTransport(port_str, {})
            transports[port_str] = t
            return t

        session = SerialGripperSession(
            serial_ports=(),
            dev_root=dev_root,
            proc_root=tmp_path / "proc",
            transport_factory=factory,
            wake_sleep_us=0,
            period_s=0.002,
        )
        try:
            assert session.online_sides == ("left",)
            # 另一会话通过别名重复打开同一物理串口应被阻塞并释放自身资源
            with pytest.raises(RuntimeError, match="占用"):
                SerialGripperSession(
                    serial_ports=[str(alias_usb0)],
                    proc_root=tmp_path / "proc",
                    transport_factory=factory,
                    wake_sleep_us=0,
                )
        finally:
            session.close()

        # 关闭后可通过别名重新打开同一物理串口
        session2 = SerialGripperSession(
            serial_ports=[str(alias_usb0)],
            proc_root=tmp_path / "proc",
            transport_factory=factory,
            wake_sleep_us=0,
            period_s=0.002,
        )
        assert session2.online_sides == ("left",)
        session2.close()
    finally:
        _close_pty_pair(m1, s1)
        _close_pty_pair(m2, s2)


def test_shared_bus_dual_port_duplicate_id_and_no_motor_release(tmp_path):
    """验证单侧、双侧共线、双端口、跨端口重复 ID 和无应答时的端口释放。"""
    m1, s1, pty1 = _create_pty_pair()
    m2, s2, pty2 = _create_pty_pair()
    try:
        # 1. 双侧共线（同一端口应答 ID 0 和 ID 1）
        bus_shared = {}

        def shared_factory(port_str):
            t = FakeBusTransport(port_str, {
                0: FakeMotor(0, output_q=1.0),
                1: FakeMotor(1, output_q=2.0),
            })
            bus_shared[port_str] = t
            return t

        s_shared = SerialGripperSession(
            serial_ports=[str(pty1)],
            proc_root=tmp_path / "proc",
            transport_factory=shared_factory,
            wake_sleep_us=0,
            period_s=0.002,
        )
        assert s_shared.online_sides == ("left", "right")
        assert len(s_shared._workers) == 1
        assert s_shared.port_assignments == {"right": str(pty1), "left": str(pty1)}
        s_shared.close()

        # 2. 双端口各一侧
        def dual_port_factory(port_str):
            if port_str == str(pty1):
                return FakeBusTransport(port_str, {0: FakeMotor(0, output_q=0.4)})
            return FakeBusTransport(port_str, {1: FakeMotor(1, output_q=0.8)})

        s_dual = SerialGripperSession(
            serial_ports=[str(pty1), str(pty2)],
            proc_root=tmp_path / "proc",
            transport_factory=dual_port_factory,
            wake_sleep_us=0,
            period_s=0.002,
        )
        assert s_dual.online_sides == ("left", "right")
        assert len(s_dual._workers) == 2
        assert s_dual.port_assignments == {"right": str(pty1), "left": str(pty2)}
        s_dual.close()

        # 3. 跨端口重复 ID：应列出两个端口并释放两个端口锁
        def duplicate_factory(port_str):
            return FakeBusTransport(port_str, {1: FakeMotor(1, output_q=0.2)})

        with pytest.raises(RuntimeError) as exc_info:
            SerialGripperSession(
                serial_ports=[str(pty1), str(pty2)],
                proc_root=tmp_path / "proc",
                transport_factory=duplicate_factory,
                wake_sleep_us=0,
            )
        assert str(pty1) in str(exc_info.value) and str(pty2) in str(exc_info.value)

        # 4. 无应答：应报错并释放两个端口锁，随后仍可立即重新打开
        def empty_factory(port_str):
            return FakeBusTransport(port_str, {})

        with pytest.raises(RuntimeError, match="未确认"):
            SerialGripperSession(
                serial_ports=[str(pty1), str(pty2)],
                proc_root=tmp_path / "proc",
                transport_factory=empty_factory,
                wake_sleep_us=0,
            )

        s_reopen = SerialGripperSession(
            serial_ports=[str(pty1)],
            proc_root=tmp_path / "proc",
            transport_factory=lambda p: FakeBusTransport(p, {0: FakeMotor(0, 0.1)}),
            wake_sleep_us=0,
        )
        assert s_reopen.online_sides == ("right",)
        s_reopen.close()
    finally:
        _close_pty_pair(m1, s1)
        _close_pty_pair(m2, s2)


def test_wakeup_foc_hold_and_gear_ratio_scaling(tmp_path):
    """验证制动握手、零增益唤醒、FOC 首帧保持实测位置与输出端换算。"""
    m1, s1, pty1 = _create_pty_pair()
    try:
        motor2 = FakeMotor(1, output_q=1.2, gear_ratio=25.0)
        motor2.needs_wakeup = True
        transport2 = FakeBusTransport(str(pty1), {1: motor2}, gear_ratio=25.0)
        session = SerialGripperSession(
            serial_ports=[str(pty1)],
            kp=5.0,
            kd=0.05,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport2,
            wake_sleep_us=0,
            period_s=0.002,
        )
        try:
            # 探测 ID 1 序列：首次 BRAKE -> 零力矩零增益 FOC 唤醒 -> 再次 BRAKE 确认
            id1_probe = [r for r in transport2.records if r["motor_id"] == 1][:3]
            assert len(id1_probe) == 3
            assert id1_probe[0]["mode"] == 0
            assert id1_probe[1]["mode"] == 1 and id1_probe[1]["kp"] == 0.0 and id1_probe[1]["kd"] == 0.0
            assert id1_probe[2]["mode"] == 0

            # 尚未下发目标时，只发送 BRAKE 帧获取反馈
            time.sleep(0.015)
            idle_foc = [r for r in transport2.records if r["motor_id"] == 1 and r["mode"] == 1][1:]
            assert not idle_foc

            fb, errs = session.read_feedback()
            assert not errs
            assert fb["left"].valid and fb["left"].position == pytest.approx(1.2)

            # 下发目标 2.0 rad；第一帧 FOC 必须保持实测位置 1.2 * 25.0，再推进到 2.0 * 25.0
            first_foc_idx_start = len(transport2.records)
            session.set_target("left", 2.0)
            assert _wait_until(
                lambda: any(
                    r["mode"] == 1 and math.isclose(r["q"], 2.0 * 25.0, rel_tol=1e-4)
                    for r in transport2.records[first_foc_idx_start:]
                )
            )
            foc_frames = [r for r in transport2.records[first_foc_idx_start:] if r["mode"] == 1]
            assert foc_frames[0]["q"] == pytest.approx(1.2 * 25.0)
            assert foc_frames[0]["kp"] == pytest.approx(5.0 / 625.0)
            assert foc_frames[0]["kd"] == pytest.approx(0.05 / 625.0)
            assert foc_frames[1]["q"] == pytest.approx(2.0 * 25.0)
        finally:
            unconfirmed = session.close()
            assert unconfirmed == {}
            assert transport2.records[-1]["mode"] == 0
    finally:
        _close_pty_pair(m1, s1)


@pytest.mark.parametrize("initial_mode", [0, 2], ids=["brake", "calibrate"])
def test_first_foc_reply_controls_retry_or_brake(tmp_path, initial_mode):
    """首次 FOC 回报仍在制动时重试，回报校准模式时下一帧必须制动。"""
    master, slave, port = _create_pty_pair()
    motor = FakeMotor(1, output_q=1.2)

    class FirstFocReply(FakeBusTransport):
        def exchange(self, motor_id, mode, *args):
            reply = super().exchange(motor_id, mode, *args)
            if motor_id == 1 and mode == self.foc_mode and not self.injected:
                self.injected = True
                return (True, motor_id, initial_mode, 40.0, 0.0, 0.0, 0)
            return reply

    bus = FirstFocReply(str(port), {1: motor})
    bus.injected = False
    try:
        session = SerialGripperSession(
            serial_ports=[str(port)], proc_root=tmp_path / "proc",
            wake_sleep_us=0, transport_factory=lambda _: bus,
        )
        try:
            session.set_target("left", 2.0)

            def commands_after_first_foc():
                frames = [r for r in bus.records if r["motor_id"] == 1]
                for index, frame in enumerate(frames):
                    if frame["mode"] == bus.foc_mode:
                        return frames[index + 1:]
                return []

            assert _wait_until(commands_after_first_foc)
            next_frame = commands_after_first_foc()[0]
            if initial_mode == bus.brake_mode:
                assert next_frame["mode"] == bus.foc_mode
                assert next_frame["q"] == pytest.approx(40.0)
            else:
                assert next_frame["mode"] == bus.brake_mode
        finally:
            session.close()
    finally:
        _close_pty_pair(master, slave)


def test_faults_stale_target_disconnect_and_unconfirmed_brake_reason(tmp_path):
    """验证错误 ID、异常模式、故障码、目标停止刷新、断线和未确认制动的处理与重开。"""
    m1, s1, pty1 = _create_pty_pair()
    try:
        # A. 错误 ID、异常模式、故障码、目标超时刷新
        motor = FakeMotor(1, output_q=1.0)
        transport = FakeBusTransport(str(pty1), {1: motor})
        session = SerialGripperSession(
            serial_ports=[str(pty1)],
            feedback_timeout_s=0.05,
            period_s=0.002,
            max_brake_attempts=3,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport,
            wake_sleep_us=0,
        )
        try:
            initial_epoch = session.read_feedback()[0]["left"].epoch
            session.set_target("left", 1.5, feedback_epoch=initial_epoch)
            assert _wait_until(
                lambda: session.read_feedback()[0]["left"].mode == 1
            )

            # 1) 目标停止刷新超过 0.05 s -> 自动停止重发 FOC 并退回 BRAKE
            assert _wait_until(
                lambda: (fb := session.read_feedback()[0]["left"]).mode == 0 and fb.valid,
                timeout_s=0.5,
            )
            recovered_epoch = session.read_feedback()[0]["left"].epoch
            assert recovered_epoch != initial_epoch
            mark = len(transport.records)
            session.set_target("left", 1.6, feedback_epoch=initial_epoch)
            assert _wait_until(lambda: len(transport.records) >= mark + 5)
            assert all(frame["mode"] == 0 for frame in transport.records[mark:])

            # 2) 重新下发进入 FOC，然后注入错误 ID -> 停止发 FOC，异常包不作为有效反馈，尝试制动
            session.set_target("left", 1.6, feedback_epoch=recovered_epoch)
            assert _wait_until(lambda: session.read_feedback()[0]["left"].mode == 1)
            motor.override_reply_id = 0
            motor.override_reply_q = 999.0
            assert _wait_until(lambda: not session.read_feedback()[0]["left"].valid)
            fb, _ = session.read_feedback()
            assert fb["left"].position != pytest.approx(999.0 / 25.0)
            assert "ID" in fb["left"].fault_reason

            # 清除错误 ID 恢复后重新同步回有效 BRAKE 反馈
            motor.override_reply_id = None
            motor.override_reply_q = None
            assert _wait_until(lambda: session.read_feedback()[0]["left"].valid)

            # 3) 注入异常模式：先测 FOC 中返回 mode=2（CALIBRATE），异常回包不作数并停止 FOC 推进
            session.set_target("left", 1.7)
            assert _wait_until(lambda: session.read_feedback()[0]["left"].mode == 1)
            motor.override_reply_mode = 2
            motor.override_reply_q = 888.0
            assert _wait_until(lambda: not session.read_feedback()[0]["left"].valid)
            fb_mode, _ = session.read_feedback()
            assert fb_mode["left"].position != pytest.approx(888.0 / 25.0)
            assert "模式" in fb_mode["left"].fault_reason
            count_after_fault = len(transport.records)
            time.sleep(0.01)
            assert all(r["mode"] == 0 for r in transport.records[count_after_fault:])
            motor.override_reply_mode = None
            motor.override_reply_q = None
            assert _wait_until(lambda: session.read_feedback()[0]["left"].valid)

            # 3b) 注入非有限位置 NaN -> 停止 FOC 并尝试制动
            session.set_target("left", 1.75)
            assert _wait_until(lambda: session.read_feedback()[0]["left"].mode == 1)
            motor.override_reply_q = math.nan
            assert _wait_until(lambda: not session.read_feedback()[0]["left"].valid)
            assert "非有限" in session.read_feedback()[0]["left"].fault_reason
            motor.override_reply_q = None
            assert _wait_until(lambda: session.read_feedback()[0]["left"].valid)

            # 4) 注入故障码 merror=4
            session.set_target("left", 1.8)
            assert _wait_until(lambda: session.read_feedback()[0]["left"].mode == 1)
            motor.merror = 4
            assert _wait_until(lambda: not session.read_feedback()[0]["left"].valid)
            assert "故障码 4" in session.read_feedback()[0]["left"].fault_reason
            motor.merror = 0
            assert _wait_until(lambda: session.read_feedback()[0]["left"].valid)

            # 5) 退出时制动未确认：进入 FOC 后让制动全部失败，断言有限次尝试并记录原因
            session.set_target("left", 1.9)
            assert _wait_until(lambda: session.read_feedback()[0]["left"].mode == 1)
            motor.brake_fail_forever = True
            before_stop = len(transport.records)
        finally:
            unconfirmed = session.close()

        assert "left" in unconfirmed and unconfirmed["left"]
        stop_brakes = [r for r in transport.records[before_stop:] if r["mode"] == 0]
        assert 1 <= len(stop_brakes) <= 3
        assert transport.closed is True

        # B. 运行中断线（exchange 抛出异常）-> 有限次制动、记录端口错误与未确认原因，释放端口可重开
        motor_dc = FakeMotor(1, output_q=0.5)
        transport_dc = FakeBusTransport(str(pty1), {1: motor_dc})
        session_dc = SerialGripperSession(
            serial_ports=[str(pty1)],
            feedback_timeout_s=0.1,
            period_s=0.002,
            max_brake_attempts=3,
            proc_root=tmp_path / "proc",
            transport_factory=lambda _p: transport_dc,
            wake_sleep_us=0,
        )
        try:
            session_dc.set_target("left", 1.0)
            assert _wait_until(lambda: session_dc.read_feedback()[0]["left"].mode == 1)
            motor_dc.raise_on_exchange = "USB disconnected"
            assert _wait_until(lambda: transport_dc.closed)
            fb_dc, port_errs = session_dc.read_feedback()
            assert not fb_dc["left"].valid
            assert "USB disconnected" in port_errs[0]
            assert "USB disconnected" in fb_dc["left"].unconfirmed_brake_reason
            assert transport_dc.closed is True
        finally:
            session_dc.close()

        # 断线结束释放后应可重新打开同一端口
        motor_reopen = FakeMotor(1, output_q=0.5)
        session_reopen = SerialGripperSession(
            serial_ports=[str(pty1)],
            proc_root=tmp_path / "proc",
            transport_factory=lambda p: FakeBusTransport(p, {1: motor_reopen}),
            wake_sleep_us=0,
        )
        assert session_reopen.online_sides == ("left",)
        session_reopen.close()
    finally:
        _close_pty_pair(m1, s1)


def test_running_legacy_server_blocks_session_startup(tmp_path):
    """检测到旧厂商服务端进程时应报出 PID 且不打开或占用串口。"""
    proc_root = tmp_path / "proc"
    proc_entry = proc_root / "4321"
    proc_entry.mkdir(parents=True)
    (proc_entry / "exe").symlink_to("/opt/old/dex1_1_gripper_server (deleted)")

    m1, s1, pty1 = _create_pty_pair()
    try:
        called = []
        with pytest.raises(RuntimeError, match="PID 4321"):
            SerialGripperSession(
                serial_ports=[str(pty1)],
                proc_root=proc_root,
                transport_factory=lambda p: called.append(p),
            )
        assert not called
    finally:
        _close_pty_pair(m1, s1)
