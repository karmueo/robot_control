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
            #include <stdexcept>
            void SerialPort::_open() {}
            void SerialPort::_set() {}
            void SerialPort::_close() {}
            bool SerialPort::sendRecv(MotorCmd* cmd, MotorData*) {
                if (cmd->id == 1) {
                    throw std::runtime_error("simulated disconnect");
                }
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
