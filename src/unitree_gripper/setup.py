"""Unitree Dex1-1 ROS 2 包的安装规则与串口 SDK 扩展构建。"""

from glob import glob
from pathlib import Path

from setuptools import Extension, find_packages, setup


PACKAGE_NAME = "unitree_gripper"
HERE = Path(__file__).resolve().parent

motor_sdk_extension = Extension(
    f"{PACKAGE_NAME}._motor_sdk",
    sources=["csrc/_motor_sdk.cpp"],
    depends=["csrc/port_worker.hpp"],
    include_dirs=["csrc", "vendor/include"],
    libraries=["UnitreeMotorSDK_Arm64", "serialport"],
    library_dirs=[str(HERE / "vendor" / "lib")],
    extra_compile_args=["-std=c++17", "-O2", "-Wall", "-Wextra"],
    extra_link_args=[
        "-Wl,-rpath,$ORIGIN/../vendor/lib:$ORIGIN/../../../../share/unitree_gripper/vendor/lib"
    ],
)


setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    ext_modules=[motor_sdk_extension],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
        (f"share/{PACKAGE_NAME}", ["package.xml", "README.md", "THIRD_PARTY_NOTICES.md", "UNITREE_SDK_LICENSE"]),
        (f"share/{PACKAGE_NAME}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE_NAME}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE_NAME}/vendor/lib", glob("vendor/lib/*")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=False,
    maintainer="FastUMI Maintainer",
    maintainer_email="maintainer@example.com",
    description="Unitree Dex1-1 夹爪 ROS 2 串口直控与实际开度反馈。",
    license="Apache-2.0 AND BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "gripper_node = unitree_gripper.gripper_node:main",
        ],
    },
)
