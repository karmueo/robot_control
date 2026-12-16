# Copyright (c) 2024 Shanghai Artificial Intelligence Laboratory
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""使用指定配置启动 RM75 驱动."""

import os
import re
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parameter_sections(section, path=""):
    """遍历参数文件中的节点选择器，支持嵌套命名空间和 ROS 通配符."""
    if not isinstance(section, dict):
        return
    wildcard = {"**": r"(?:/\w+)*", "*": r"/\w+"}
    for key, value in section.items():
        if key == "ros__parameters":
            if isinstance(value, dict) and value:
                yield path, value
        elif isinstance(key, str) and isinstance(value, dict):
            parts = key.strip("/").split("/")
            pattern = "".join(wildcard.get(part, "/" + re.escape(part)) for part in parts)
            yield from _parameter_sections(value, path + pattern)


def _launch_arm(context):
    config = Path(LaunchConfiguration("arm_config").perform(context)).expanduser().resolve()
    if not config.is_file() or not os.access(config, os.R_OK):
        raise RuntimeError(f"无法读取 RM75 配置文件：{config}")
    namespace = context.launch_configurations.get("ros_namespace", "").strip("/")
    node_name = f"/{namespace}/rm_driver" if namespace else "/rm_driver"
    try:
        settings = yaml.safe_load(config.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise RuntimeError(f"无法解析 RM75 配置文件 {config}: {error}") from error
    sections = list(_parameter_sections(settings))
    applied = [params for pattern, params in sections if re.fullmatch(pattern, node_name)]
    if not applied:
        raise RuntimeError(f"RM75 配置文件 {config} 缺少适用于 {node_name} 的 ros__parameters")
    if (any("arm_ip" in params for _, params in sections) and
            not any("arm_ip" in params for params in applied)):
        raise RuntimeError(f"RM75 配置文件 {config} 中的 arm_ip 未应用到 {node_name}")
    return [Node(package="rm_driver", executable="rm_driver", output="screen",
                 parameters=[str(config)], on_exit=Shutdown(reason="RM75 驱动已退出"))]


def generate_launch_description():
    share = Path(get_package_share_directory("rm_driver"))
    return LaunchDescription([
        DeclareLaunchArgument("arm_config", default_value=str(share / "config/rm_75_config.yaml")),
        OpaqueFunction(function=_launch_arm),
    ])
