# ROS 2 机械臂和夹爪控制

## 1 概述

本工作区用于在 Ubuntu 22.04 和 ROS 2 Humble 下控制睿尔曼 RM75 机械臂和宇树 Dex1-1 夹爪。两台设备可分别启动，也可通过组合启动文件一起运行。

Dex1-1 随包 SDK 适用于 Linux AArch64。x86-64 主机可单独构建机械臂驱动和接口包。

## 2 src 目录结构与项目作用

```text
src/
├── rm_driver/
│   ├── config/
│   ├── doc/
│   ├── include/
│   ├── launch/
│   ├── lib/
│   ├── src/
│   └── test/
├── rm_ros_interfaces/
│   ├── msg/
│   └── srv/
├── robot_control_bringup/
│   ├── config/
│   ├── launch/
│   └── test/
├── unitree_gripper/
│   ├── config/
│   ├── csrc/
│   ├── launch/
│   ├── resource/
│   ├── test/
│   ├── unitree_gripper/
│   └── vendor/
└── usb_camera/
    ├── config/
    ├── include/
    ├── launch/
    ├── src/
    └── test/
```

| ROS 2 包 | 作用 |
| --- | --- |
| [rm_driver](src/rm_driver) | 连接睿尔曼机械臂控制器，接收 ROS 2 运动指令并发布机械臂状态。 |
| [rm_ros_interfaces](src/rm_ros_interfaces) | 定义机械臂驱动与上层节点通信使用的自定义消息（`msg/`）和服务（`srv/`）。 |
| [robot_control_bringup](src/robot_control_bringup) | 通过 `rm75_dex1.launch.py` 一起启动 RM75 机械臂和 Dex1-1 夹爪，可按清单启动一台或多台 USB 相机。 |
| [unitree_gripper](src/unitree_gripper) | 接收归一化开度指令，通过串口控制 Dex1-1 夹爪，并根据电机位置发布实际开度。 |
| [usb_camera](src/usb_camera/README.md) | 通过 V4L2 采集 USB 相机的原生 JPEG，独立启动时默认发布到 `/usb_camera/image_raw/compressed`。 |

## 3 第三方来源

驱动与消息源自 karmueo/ros2_rm_robot 的 17b4ba0a3516a3ace33b2889532358f43e698d78，夹爪桥源自 FastUMI_Data 的 3be406be7629f24cc1d62f480e4eee048cf69330。随包 SDK 保留各自版权声明。[Unitree 第三方说明](src/unitree_gripper/THIRD_PARTY_NOTICES.md)
