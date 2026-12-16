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

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def load_driver_params(config_path):
    with open(config_path, "r") as config_file:
        return yaml.safe_load(config_file)["rm_driver"]["ros__parameters"]


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory("rm_driver"), "config")

    left_config = os.path.join(config_dir, "rm_rx75_left_config.yaml")
    right_config = os.path.join(config_dir, "rm_rx75_right_config.yaml")

    left_driver = Node(
        package="rm_driver",
        executable="rm_driver",
        namespace="left_arm",
        parameters=[load_driver_params(left_config)],
        output="screen",
    )

    right_driver = Node(
        package="rm_driver",
        executable="rm_driver",
        namespace="right_arm",
        parameters=[load_driver_params(right_config)],
        output="screen",
    )

    return LaunchDescription([
        left_driver,
        right_driver,
    ])
