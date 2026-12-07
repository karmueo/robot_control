#!/usr/bin/env bash
# 准备 Dex1-1 串口直控扩展的构建与运行依赖，不构建或导入夹爪专用 CycloneDDS。
set -eo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
pkg_dir="$workspace/src/unitree_gripper"

if [[ "$(uname -m)" != "aarch64" ]]; then
    echo "Dex1-1 Motor SDK 扩展要求 Linux aarch64" >&2
    exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "未找到 ROS 2 Humble (/opt/ros/humble/setup.bash)" >&2
    exit 1
fi
source /opt/ros/humble/setup.bash

# 检查串口 C++ 扩展构建所需的编译器、Python 头文件、libserialport 与随包 SDK。
command -v g++ >/dev/null 2>&1 || command -v c++ >/dev/null 2>&1 || {
    echo "缺少 C++ 编译器（g++ / c++）" >&2
    exit 1
}

if command -v pkg-config >/dev/null 2>&1; then
    pkg-config --exists libserialport || {
        echo "缺少 libserialport 开发包，请安装 libserialport-dev" >&2
        exit 1
    }
elif [[ ! -f /usr/include/libserialport.h ]]; then
    echo "缺少 /usr/include/libserialport.h，请安装 libserialport-dev" >&2
    exit 1
fi

for required_file in \
    "$pkg_dir/vendor/lib/libUnitreeMotorSDK_Arm64.so" \
    "$pkg_dir/vendor/include/serialPort/SerialPort.h" \
    "$pkg_dir/vendor/include/unitreeMotor/unitreeMotor.h"; do
    if [[ ! -f "$required_file" ]]; then
        echo "缺少随包 SDK 文件: $required_file" >&2
        exit 1
    fi
done

/usr/bin/python3 - "$pkg_dir" <<'PY'
import ctypes
import ctypes.util
import pathlib
import sys
import sysconfig

import rclpy  # noqa: F401
import setuptools  # noqa: F401

pkg_dir = pathlib.Path(sys.argv[1])
include_dir = pathlib.Path(sysconfig.get_path("include"))
if not (include_dir / "Python.h").is_file():
    raise RuntimeError(f"缺少 Python C 头文件 ({include_dir / 'Python.h'})，请安装 python3-dev")

serialport_name = ctypes.util.find_library("serialport") or "libserialport.so.0"
ctypes.CDLL(serialport_name)
ctypes.CDLL(str(pkg_dir / "vendor" / "lib" / "libUnitreeMotorSDK_Arm64.so"))
print("Dex1-1 串口控制依赖已就绪")
PY

if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    echo "提示: 当前用户 $(id -un) 尚未加入 dialout 组，访问 /dev/ttyUSB* 可能需要串口权限。" >&2
fi
