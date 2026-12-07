#!/usr/bin/env bash
# 在 Jetson ROS 2 Humble 环境中启动 Dex1-1 串口直控 ROS 节点。
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
CONFIG_FILE="${SCRIPT_DIR}/config/gripper.yaml"
NETWORK_INTERFACE=""

usage() {
    echo "用法: $0 [-c 配置文件] [-n 网卡(已弃用)]"
}

fail() {
    echo "error: $*" >&2
    exit 1
}

while getopts ":c:n:h" option; do
    case "${option}" in
        c) CONFIG_FILE="${OPTARG}" ;;
        n)
            [[ -n "${OPTARG}" ]] || fail "-n 指定的网卡不能为空"
            NETWORK_INTERFACE="${OPTARG}"
            echo "warning: -n 参数已弃用，夹爪现已直接通过串口控制；如需指定串口请使用 -c 传入配置文件。" >&2
            ;;
        h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
[[ $# -eq 0 ]] || { usage >&2; exit 2; }
[[ -f "${CONFIG_FILE}" ]] || fail "夹爪配置文件不存在: ${CONFIG_FILE}"
CONFIG_FILE="$(realpath -- "${CONFIG_FILE}")"

[[ "$(uname -m)" == "aarch64" ]] || fail "Dex1-1 Motor SDK 要求 Linux aarch64"
[[ -f /opt/ros/humble/setup.bash ]] || fail "未找到 ROS 2 Humble"
[[ -f "${WORKSPACE}/install/setup.bash" ]] \
    || fail "工作区尚未构建；请在控制工作区中构建 unitree_gripper"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WORKSPACE}/install/setup.bash"
set -u

PACKAGE_PREFIX="$(ros2 pkg prefix unitree_gripper 2>/dev/null)" \
    || fail "未找到已构建的 unitree_gripper；请在控制工作区中构建该包"
PACKAGE_SHARE="${PACKAGE_PREFIX}/share/unitree_gripper"
[[ -f "${PACKAGE_SHARE}/vendor/lib/libUnitreeMotorSDK_Arm64.so" ]] \
    || fail "缺少已安装的 Unitree 动态库；请重新构建 unitree_gripper"
[[ -f "${PACKAGE_SHARE}/launch/gripper.launch.py" ]] \
    || fail "缺少 launch 文件；请重新构建 unitree_gripper"

LAUNCH_ARGUMENTS=("config_file:=${CONFIG_FILE}")
if [[ -n "${NETWORK_INTERFACE}" ]]; then
    LAUNCH_ARGUMENTS+=("network_interface:=${NETWORK_INTERFACE}")
fi
exec ros2 launch unitree_gripper gripper.launch.py "${LAUNCH_ARGUMENTS[@]}"
