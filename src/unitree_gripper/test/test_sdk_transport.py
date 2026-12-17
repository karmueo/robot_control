"""在隔离子进程中验证原生串口异常与无应答，避免访问实际电机。"""

import os
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest

from unitree_gripper import _motor_sdk


def _run_sdk_probe(tmp_path, script, preload=None):
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join([
        str(Path(_motor_sdk.__file__).resolve().parents[1]), env.get("PYTHONPATH", "")
    ])
    if preload:
        env["LD_PRELOAD"] = str(preload)
    result = subprocess.run(
        [sys.executable, "-c", "from unitree_gripper import _motor_sdk\n" + textwrap.dedent(script)],
        cwd=tmp_path, env=env, text=True, capture_output=True, timeout=10,
    )
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_sdk_missing_port_raises_oserror(tmp_path):
    _run_sdk_probe(tmp_path, """
        try:
            _motor_sdk.SdkTransport("missing-serial-device")
        except OSError:
            pass
        else:
            raise AssertionError("无效串口应触发 OSError")
    """)


@pytest.fixture(scope="module")
def serial_stub(tmp_path_factory):
    """在 SDK 串口边界模拟超时和断开，保留真实的 C++/Python 绑定。"""
    root = tmp_path_factory.mktemp("sdk-stub")
    library = root / "serial_stub.so"
    includes = Path(__file__).resolve().parents[1] / "vendor" / "include"
    subprocess.run(
        ["c++", "-std=c++17", "-shared", "-fPIC", "-I", str(includes),
         "-x", "c++", "-", "-o", str(library)],
        input=textwrap.dedent("""
            #include "serialPort/SerialPort.h"
            #include <atomic>
            #include <cstdlib>
            #include <stdexcept>
            void SerialPort::_open() {}
            void SerialPort::_set() {}
            void SerialPort::_close() {}
            bool SerialPort::sendRecv(MotorCmd* cmd, MotorData*) {
                // 只暂停首次探测，让另一串口在探测期间完成收发。
                static std::atomic<bool> first{true};
                if (std::getenv("PROBE_READY_FD") && first.exchange(false)) {
                    char token = '1';
                    if (write(std::atoi(std::getenv("PROBE_READY_FD")), &token, 1) != 1 ||
                        read(std::atoi(std::getenv("PROBE_RESUME_FD")), &token, 1) != 1) {
                        throw std::runtime_error("probe synchronization failed");
                    }
                }
                if (cmd->id == 1) {
                    throw std::runtime_error("simulated disconnect");
                }
                std::cout << "[WARNING] SerialPort::recv, unblock version, wait time out" << std::endl;
                std::cout << "[WARNING] motor id=" << cmd->id << " does not reply" << std::endl;
                std::cout << "[WARNING] Receive data CRC error" << std::endl;
                return false;
            }
        """),
        text=True, check=True,
    )
    return library


def test_sdk_exchange_exception_becomes_oserror(tmp_path, serial_stub):
    _run_sdk_probe(tmp_path, """
        transport = _motor_sdk.SdkTransport("simulated-port")
        try:
            transport.exchange(1, 0, 0, 0, 0, 0, 0, 1)
        except OSError as exc:
            assert "simulated disconnect" in str(exc)
        else:
            raise AssertionError("串口断开应触发 OSError")
        finally:
            transport.close()
    """, serial_stub)


def test_sdk_timeout_returns_empty_feedback(tmp_path, serial_stub):
    _run_sdk_probe(tmp_path, """
        transport = _motor_sdk.SdkTransport("simulated-port")
        try:
            reply = transport.exchange(0, 0, 0, 0, 0, 0, 0, 1)
            assert reply == (False, -1, -1, 0.0, 0.0, 0.0, 0), reply
        finally:
            transport.close()
    """, serial_stub)


def test_probe_filters_only_expected_timeouts(tmp_path, serial_stub):
    stdout = _run_sdk_probe(tmp_path, """
        transport = _motor_sdk.SdkTransport("simulated-port")
        try:
            assert _motor_sdk.probe_motor(transport, 0)["status"] == "absent"
            assert _motor_sdk.probe_motor(transport, 1)["status"] == "fault"
            transport.exchange(0, 0, 0, 0, 0, 0, 0, 1)
        finally:
            transport.close()
    """, serial_stub)
    assert stdout.count("wait time out") == 1
    assert stdout.count("motor id=0 does not reply") == 1
    assert stdout.count("Receive data CRC error") > 1


def test_probe_preserves_concurrent_exchange_warnings(tmp_path, serial_stub):
    """两串口使用同一电机 ID，普通收发的超时日志必须保留。"""
    stdout = _run_sdk_probe(tmp_path, """
        from concurrent.futures import ThreadPoolExecutor
        import os

        ready_read, ready_write = os.pipe()
        resume_read, resume_write = os.pipe()
        os.environ["PROBE_READY_FD"] = str(ready_write)
        os.environ["PROBE_RESUME_FD"] = str(resume_read)
        probing = _motor_sdk.SdkTransport("probe-port")
        active = _motor_sdk.SdkTransport("active-port")
        with ThreadPoolExecutor(max_workers=1) as pool:
            probe = pool.submit(_motor_sdk.probe_motor, probing, 0)
            try:
                assert os.read(ready_read, 1) == b"1"
                active.exchange(0, 0, 0, 0, 0, 0, 0, 1)
            finally:
                os.write(resume_write, b"1")
            assert probe.result()["status"] == "absent"
        probing.close()
        active.close()
    """, serial_stub)
    assert stdout.count("wait time out") == 1
    assert stdout.count("motor id=0 does not reply") == 1
    assert stdout.count("Receive data CRC error") > 1
