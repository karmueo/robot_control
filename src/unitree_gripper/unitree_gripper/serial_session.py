"""Unitree Dex1-1 夹爪逐端口串口会话、端口锁与电机探测管理。"""

from dataclasses import dataclass
import os
from pathlib import Path
import stat
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from unitree_gripper import _motor_sdk


DEFAULT_RIGHT_MOTOR_ID = 0
DEFAULT_LEFT_MOTOR_ID = 1
DEFAULT_PORT_PATTERNS: Tuple[str, ...] = ("ttyUSB*", "ttyCH343USB*", "ttyACM*")


@dataclass(frozen=True)
class MotorFeedback:
    """单侧电机的最新反馈快照（输出端单位）。"""

    valid: bool
    position: float
    velocity: float
    torque: float
    timestamp_s: float
    mode: int
    entered_foc: bool
    fault_reason: str
    unconfirmed_brake_reason: str
    epoch: int = 0


def find_running_server_pids(proc_root: Path = Path("/proc")) -> List[str]:
    """查找正在运行的旧厂商服务端 `dex1_1_gripper_server` PID。"""
    pids: List[str] = []
    if not proc_root.is_dir():
        return pids
    for process in proc_root.iterdir():
        if not process.name.isdigit():
            continue
        try:
            executable = os.readlink(process / "exe")
        except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
            continue
        if Path(executable.removesuffix(" (deleted)")).name == "dex1_1_gripper_server":
            pids.append(process.name)
    return sorted(pids, key=int)


def ensure_no_running_server(proc_root: Path = Path("/proc")) -> None:
    """若检测到旧厂商服务端进程，拒绝启动并提示对应 PID。"""
    pids = find_running_server_pids(proc_root)
    if pids:
        joined = ", ".join(pids)
        raise RuntimeError(
            f"检测到旧夹爪服务端 dex1_1_gripper_server 正在运行（PID {joined}），"
            "拒绝打开串口。请先停止旧服务端后重试。"
        )


def _device_identity(path: Path) -> Tuple[str, Optional[int]]:
    """生成用于去重的设备物理标识，优先使用字符设备主次设备号。"""
    real = os.path.realpath(path)
    try:
        st = os.stat(real)
        if stat.S_ISCHR(st.st_mode):
            return ("chr", int(st.st_rdev))
    except OSError:
        pass
    return ("path", hash(real))


def resolve_serial_ports(
    serial_ports: Sequence[str] = (),
    dev_root: Path = Path("/dev"),
) -> Tuple[List[Path], bool]:
    """解析并去重候选串口路径，返回 (去重后路径列表, 是否显式配置)。"""
    cleaned = [str(item).strip() for item in serial_ports if str(item).strip()]
    if len(cleaned) != len(list(serial_ports)):
        raise RuntimeError("serial_ports 中不能包含空路径")

    deduped: List[Path] = []
    seen: set = set()

    if cleaned:
        for raw in cleaned:
            candidate = Path(raw).expanduser()
            if not candidate.exists():
                raise RuntimeError(f"指定的夹爪串口不存在: {raw}")
            if not candidate.is_char_device():
                raise RuntimeError(f"指定路径不是串口字符设备: {raw}")
            if not os.access(candidate, os.R_OK | os.W_OK):
                raise RuntimeError(f"当前用户无权读写指定的夹爪串口: {raw}")
            ident = (_device_identity(candidate), os.path.realpath(candidate))
            # 当两个别名指向同一字符设备时，st_rdev 相同，只保留首次出现的路径。
            phys_key = ident[0] if ident[0][0] == "chr" else ident[1]
            if phys_key not in seen:
                seen.add(phys_key)
                deduped.append(candidate)
        return deduped, True

    discovered = sorted(
        {
            path
            for pattern in DEFAULT_PORT_PATTERNS
            for path in dev_root.glob(pattern)
            if path.is_char_device()
        }
    )
    if not discovered:
        raise RuntimeError("未发现夹爪串口（ttyUSB*、ttyCH343USB*、ttyACM*）")
    accessible = [path for path in discovered if os.access(path, os.R_OK | os.W_OK)]
    if not accessible:
        raise RuntimeError(
            "当前用户无权读写任何夹爪串口: "
            + ", ".join(str(path) for path in discovered)
        )
    for path in accessible:
        ident = _device_identity(path)
        phys_key = ident if ident[0] == "chr" else os.path.realpath(path)
        if phys_key not in seen:
            seen.add(phys_key)
            deduped.append(path)
    return deduped, False


class SerialGripperSession:
    """管理所有在线串口的 PortWorker、探测与安全退出制动。"""

    def __init__(
        self,
        serial_ports: Sequence[str] = (),
        kp: float = 5.0,
        kd: float = 0.05,
        feedback_timeout_s: float = 0.5,
        period_s: float = 0.002,
        max_brake_attempts: int = 3,
        wake_sleep_us: int = 2000,
        dev_root: Path = Path("/dev"),
        proc_root: Path = Path("/proc"),
        lock_ports: bool = True,
        transport_factory: Optional[Callable[[str], Any]] = None,
        *,
        right_motor_id: int = DEFAULT_RIGHT_MOTOR_ID,
        left_motor_id: int = DEFAULT_LEFT_MOTOR_ID,
    ) -> None:
        """先校验逻辑侧与物理 ID 的一一对应关系，再探测串口并启动会话。"""
        if (type(right_motor_id) is not int or type(left_motor_id) is not int
                or {right_motor_id, left_motor_id} != {0, 1}):
            raise ValueError("right_motor_id 和 left_motor_id 必须分别为不同的整数 0、1")
        # 同一会话的命令、反馈、异常和退出制动共用一份映射。
        self._side_by_id = {right_motor_id: "right", left_motor_id: "left"}
        ensure_no_running_server(proc_root)
        candidates, explicit = resolve_serial_ports(serial_ports, dev_root=dev_root)
        factory = transport_factory or (lambda path: _motor_sdk.SdkTransport(path))

        self._workers: List[_motor_sdk.PortWorker] = []
        self._side_routes: Dict[str, Tuple[_motor_sdk.PortWorker, int]] = {}
        self._port_by_motor_id: Dict[int, str] = {}
        self._closed = False

        # 启动阶段暂存已取得但尚未交给 PortWorker 的资源，确保失败时全部释放。
        staged: List[Tuple[str, Any, int, List[int], List[dict]]] = []
        busy_ports: List[str] = []
        probe_errors: List[str] = []

        try:
            for port_path in candidates:
                port_str = str(port_path)
                lock_fd = -1
                transport = None
                try:
                    if lock_ports:
                        lock_fd = _motor_sdk.acquire_port_lock(port_str)
                    transport = factory(port_str)
                except BlockingIOError as exc:
                    if lock_fd >= 0:
                        _motor_sdk.release_port_lock(lock_fd)
                    if explicit:
                        raise RuntimeError(str(exc)) from exc
                    busy_ports.append(port_str)
                    continue
                except Exception as exc:
                    if transport is not None:
                        try:
                            transport.close()
                        except Exception:
                            pass
                    if lock_fd >= 0:
                        _motor_sdk.release_port_lock(lock_fd)
                    if explicit:
                        raise RuntimeError(f"打开串口 {port_str} 失败: {exc}") from exc
                    probe_errors.append(f"{port_str}: {exc}")
                    continue

                matched_ids: List[int] = []
                matched_probes: List[dict] = []
                try:
                    for motor_id in (0, 1):
                        probe = _motor_sdk.probe_motor(
                            transport, motor_id, wake_sleep_us=wake_sleep_us
                        )
                        status = probe["status"]
                        if status == "fault":
                            raise RuntimeError(
                                f"串口 {port_str} 电机 ID {motor_id} 探测异常: {probe['error_reason']}"
                            )
                        if status == "ready":
                            if motor_id in self._port_by_motor_id:
                                prev_port = self._port_by_motor_id[motor_id]
                                raise RuntimeError(
                                    f"电机 ID {motor_id}（{self._side_by_id[motor_id]}）"
                                    f"在多个串口上重复应答: {prev_port}, {port_str}"
                                )
                            self._port_by_motor_id[motor_id] = port_str
                            matched_ids.append(motor_id)
                            matched_probes.append(probe)
                except Exception:
                    try:
                        transport.close()
                    except Exception:
                        pass
                    if lock_fd >= 0:
                        _motor_sdk.release_port_lock(lock_fd)
                    raise

                if not matched_ids:
                    try:
                        transport.close()
                    except Exception:
                        pass
                    if lock_fd >= 0:
                        _motor_sdk.release_port_lock(lock_fd)
                    continue

                staged.append((port_str, transport, lock_fd, matched_ids, matched_probes))

            if not staged:
                if busy_ports:
                    raise RuntimeError(
                        f"串口已被占用: {', '.join(busy_ports)}；启动探测未确认任何可用电机"
                    )
                detail = f"；错误: {'; '.join(probe_errors)}" if probe_errors else ""
                checked = ", ".join(str(p) for p in candidates)
                raise RuntimeError(
                    f"启动探测未确认任何 Dex1-1 电机（已检查串口: {checked}）{detail}"
                )

            while staged:
                port_str, transport, lock_fd, motor_ids, probes = staged[0]
                worker = _motor_sdk.PortWorker(
                    port_str,
                    transport,
                    probes,
                    motor_ids,
                    float(kp),
                    float(kd),
                    float(feedback_timeout_s),
                    float(period_s),
                    int(max_brake_attempts),
                    int(lock_fd),
                )
                # PortWorker 现在接管了 transport 和 lock_fd 的所有权。
                staged.pop(0)
                self._workers.append(worker)
                for motor_id in motor_ids:
                    self._side_routes[self._side_by_id[motor_id]] = (worker, motor_id)

            for worker in self._workers:
                worker.start()
        except Exception:
            for _, transport, lock_fd, _, _ in staged:
                try:
                    transport.close()
                except Exception:
                    pass
                if lock_fd >= 0:
                    _motor_sdk.release_port_lock(lock_fd)
            self.close()
            raise

    @property
    def online_sides(self) -> Tuple[str, ...]:
        """返回启动时确认在线的侧别。"""
        return tuple(side for side in ("left", "right") if side in self._side_routes)

    @property
    def port_assignments(self) -> Dict[str, str]:
        """返回各侧别对应的串口路径。"""
        return {
            self._side_by_id[motor_id]: port
            for motor_id, port in self._port_by_motor_id.items()
        }

    def set_target(self, side: str, output_rad: float, *, feedback_epoch: Optional[int] = None) -> None:
        """更新指定侧的目标，给定反馈代次时拒绝经过断线恢复的目标。"""
        route = self._side_routes.get(side)
        if route is not None:
            worker, motor_id = route
            if feedback_epoch is None:
                worker.set_target(motor_id, float(output_rad))
            else:
                worker.set_target(motor_id, float(output_rad), feedback_epoch)

    def clear_target(self, side: str) -> None:
        """清除指定侧的待发目标。"""
        route = self._side_routes.get(side)
        if route is not None:
            worker, motor_id = route
            worker.clear_target(motor_id)

    def read_feedback(self) -> Tuple[Dict[str, MotorFeedback], List[str]]:
        """读取全部在线侧的最新反馈快照及串口级错误。"""
        feedback: Dict[str, MotorFeedback] = {}
        port_errors: List[str] = []
        for worker in self._workers:
            snap = worker.snapshot()
            if snap["port_error"]:
                port_errors.append(f"{snap['port_name']}: {snap['port_error']}")
            for motor_id, info in snap["motors"].items():
                side = self._side_by_id.get(int(motor_id))
                if side is None:
                    continue
                feedback[side] = MotorFeedback(
                    valid=bool(info["valid"]),
                    position=float(info["position"]),
                    velocity=float(info["velocity"]),
                    torque=float(info["torque"]),
                    timestamp_s=float(info["timestamp_s"]),
                    mode=int(info["mode"]),
                    entered_foc=bool(info["entered_foc"]),
                    fault_reason=str(info["fault_reason"]),
                    unconfirmed_brake_reason=str(info["unconfirmed_brake_reason"]),
                    epoch=int(info["epoch"]),
                )
        return feedback, port_errors

    def close(self) -> Dict[str, str]:
        """停止全部工作线程、执行退出制动并释放串口，返回未确认制动的侧及原因。"""
        if self._closed:
            return {}
        self._closed = True
        unconfirmed: Dict[str, str] = {}
        for worker in self._workers:
            try:
                snap = worker.stop()
            except Exception as exc:
                for side, (owner, _) in self._side_routes.items():
                    if owner is worker:
                        unconfirmed[side] = str(exc)
                continue
            if not isinstance(snap, dict):
                continue
            for motor_id, info in snap.get("motors", {}).items():
                reason = str(info.get("unconfirmed_brake_reason", ""))
                if reason:
                    side = self._side_by_id.get(int(motor_id), f"id_{motor_id}")
                    unconfirmed[side] = reason
        return unconfirmed
