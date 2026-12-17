# 一键启动 RM75 机械臂与 Dex1-1 夹爪

## 目录

- [1 首次构建](#sec-1)
- [2 启动前检查](#sec-2)
  - [2.1 机械臂与夹爪](#sec-2-1)
  - [2.2 USB 相机（可选）](#sec-2-2)
- [3 一键启动](#sec-3)
  - [3.1 默认启动](#sec-3-1)
  - [3.2 使用已安装的相机清单](#sec-3-2)
  - [3.3 使用现场配置](#sec-3-3)
  - [3.4 兼容旧版单相机](#sec-3-4)
- [4 检查运行状态与接口](#sec-4)
- [附录](#appendix)
  - [表格名录](#table-index)

适用于 Ubuntu 22.04（AArch64）、ROS 2 Humble 和 Bash。请在工作区根目录执行命令。默认启动机械臂和夹爪，可选一台或多台 USB 相机。已构建工作区可从[启动前检查](#sec-2)开始。

<a id="sec-1"></a>

## 1 首次构建

先按[夹爪准备步骤](../unitree_gripper/README.md#首次准备与构建)准备串口和 Motor SDK 依赖。

```bash
# 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash
```

<a id="table-1"></a>

表 1 工作区环境加载参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 脚本路径 | 在当前终端加载环境 | 输入文件 | 必填。构建前用 `/opt/ros/humble/setup.bash`，构建后用 `install/setup.bash` |

```bash
# 构建组合启动包及其工作区依赖
colcon build \
  --packages-up-to robot_control_bringup
```

<a id="table-2"></a>

表 2 工作区构建参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `--packages-up-to` | 构建指定包及其依赖 | 输入包名 | 可指定一个或多个包，省略时默认构建工作区中的所有包 |

<a id="sec-2"></a>

## 2 启动前检查

**先设置电子围栏。** RM75 第三代控制器的规划和控制固件须为 V1.6.7 或以上。在示教端（默认 `10.6.6.50`）进入「机械臂配置 → 电子围栏」，应用现场长方体边界。组合启动会按墙内、整臂模式启用围栏。驱动在开放运动接口前回读配置，配置无效、使能失败或回读不一致时整组退出。[睿尔曼电子围栏设置](https://develop.realman-robotics.com/robot/teachingPendant/setting/#电子围栏) · [固件版本说明](https://develop.realman-robotics.com/robot/releaseNotes/releaseNotes/#v-1-6-7)

<a id="sec-2-1"></a>

### 2.1 机械臂与夹爪

- 确认主机可访问控制器，控制器能向 `udp_ip` 发送反馈。
- 确认当前用户可读写夹爪串口。关闭占用该串口的节点和[旧服务](../unitree_gripper/README.md#停用旧服务与回退步骤) `dex1_1_gripper_server`。
- 核对[机械臂配置](../rm_driver/config/rm_75_config.yaml)和[夹爪配置](../unitree_gripper/config/gripper.yaml)。如需修改，编辑源码中的 YAML，按[现场配置](#sec-3-3)启动。

<a id="table-3"></a>

表 3 机械臂与夹爪连接配置

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `arm_ip` | 控制器 IP | 输入地址 | 随包值 `10.6.6.50`，填控制器 IPv4 地址 |
| `tcp_port` | 控制器 TCP 端口 | 输入整数 | 随包值 `8080`，与控制器一致 |
| `udp_ip` | 接收反馈的主机 IP | 输入地址 | 随包值 `10.6.6.183`，填主机 IPv4 地址 |
| `udp_port` | 接收反馈的 UDP 端口 | 输入整数 | 随包值 `8089`，与反馈目标端口一致 |
| `serial_ports` | 选择夹爪串口 | 输入路径列表 | 省略或 `[]` 时[自动发现](../unitree_gripper/launch/gripper.launch.py)，也可填写实际的 `/dev/serial/by-id/…` 路径 |

<a id="sec-2-2"></a>

### 2.2 USB 相机（可选）

不用相机可跳至[一键启动](#sec-3)。默认清单启用 `4.2` 端口的末端相机 `wrist` 和 `1.4.4` 端口的固定相机 `fixed`。确认当前用户可读写每个视频节点，且[相机支持所选 MJPEG 模式](../usb_camera/README.md#12-配置相机)。

```bash
# 查看 USB 物理端口与视频节点的对应关系
ls -l /dev/v4l/by-path/
```

<a id="table-4"></a>

表 4 相机端口查询参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `-l` | 显示权限和符号链接目标 | 行为控制项 | 省略时默认只列名称 |
| 目录 | 指定设备链接目录 | 输入目录 | 本例为 `/dev/v4l/by-path/`，省略时列出当前目录 |

端口或相机数量与默认清单不同时，编辑 [usb_cameras.yaml](config/usb_cameras.yaml)。以下为双相机示例，按上一步结果替换两条路径，再按[现场配置](#sec-3-3)启动。

```yaml
cameras:
  wrist:
    video_device: /dev/v4l/by-path/platform-3610000.usb-usb-0:4.2:1.0-video-index0
  external:
    enabled: true
    video_device: /dev/v4l/by-path/platform-3610000.usb-usb-0:4.3:1.0-video-index0
    width: 1280
    height: 720
    fps: 30
    publish_reliability: best_effort
```

[组合启动文件](launch/rm75_dex1.launch.py)逐台读取清单，未指定的采集模式和可靠性继承[驱动默认值](../usb_camera/config/usb_camera.yaml)。

<a id="table-5"></a>

表 5 USB 相机清单配置

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `cameras` | 按名称列出相机 | 输入映射 | 必填，开启相机时至少启用一台 |
| `cameras.<名称>` | 设置实例名称 | 输入映射键 | 必填且唯一。仅用英文字母、数字和下划线，不能以数字开头 |
| `enabled` | 启用该相机 | 行为控制项 | 默认 `true`，设为 `false` 时跳过 |
| `video_device` | 绑定主视频节点 | 输入设备路径 | 启用时必填且不能重复，格式为 `/dev/v4l/by-path/*-video-index0` |
| `frame_id` | 指定光学坐标系 | 输入字符串 | 默认 `<名称>_camera_optical_frame`，须非空且不能重复 |
| `width` | 图像宽度（像素） | 输入正整数 | 默认 `1920` |
| `height` | 图像高度（像素） | 输入正整数 | 默认 `1080` |
| `fps` | 每秒帧数 | 输入正整数 | 默认 `30` |
| `publish_reliability` | 选择图像可靠性 | 行为控制项 | 默认 `reliable`，也可用 `best_effort` |

<a id="sec-3"></a>

## 3 一键启动

```bash
# 在启动终端加载工作区环境
source \
  install/setup.bash
```

以下方式**只选一种**。日志显示在当前终端。按 `Ctrl+C` 停止整组，任一设备进程退出也会结束组合启动。[机械臂启动文件](../rm_driver/launch/rm_75_driver.launch.py) · [夹爪启动文件](../unitree_gripper/launch/gripper.launch.py) · [相机启动文件](../usb_camera/launch/usb_camera.launch.py)

<a id="sec-3-1"></a>

### 3.1 默认启动

```bash
# 使用随包配置启动机械臂和夹爪
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py
```

[启动参数](launch/rm75_dex1.launch.py)用 `名称:=值` 传入，相对路径从当前目录解析。相机关闭时忽略两种相机配置，开启时两者不能同时指定。

<a id="table-6"></a>

表 6 组合启动命令与参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 包名 | 定位启动包 | 输入包名 | 按包启动时必填，使用 `robot_control_bringup` |
| 启动文件 | 选择组合启动入口 | 输入文件名 | 按包启动时必填，使用 `rm75_dex1.launch.py` |
| `arm_config` | 机械臂 ROS 参数 | 输入 YAML 文件 | 默认读取已安装的 `rm_driver/config/rm_75_config.yaml` |
| `gripper_config_file` | 夹爪 ROS 参数 | 输入 YAML 文件 | 默认读取已安装的 `unitree_gripper/config/gripper.yaml` |
| `gripper_network_interface` | 兼容旧版网卡参数，已弃用 | 输入字符串 | 默认空字符串，非空时提示迁移。串口仍由 `serial_ports` 决定 |
| `enable_usb_camera` | 开启 USB 相机 | 行为控制项 | 默认 `false`，设为 `true` 时开启 |
| `cameras_config` | 选择相机清单 | 输入 YAML 文件 | 两种配置均留空时，默认读取已安装的 `robot_control_bringup/config/usb_cameras.yaml` |
| `camera_config` | 使用旧版单相机 ROS 参数 | 输入 YAML 文件 | 默认留空，指定后保留原话题前缀 |
| `-n`、`--noninteractive` | 禁用交互 | 行为控制项 | 标准输入不是终端时默认开启 |
| `-d`、`--debug` | 输出调试日志 | 行为控制项 | 默认关闭 |
| `-p`、`--print`、`--print-description` | 仅打印启动描述 | 行为控制项 | 默认关闭，与 `-s` 互斥 |
| `-s`、`--show-args`、`--show-arguments` | 仅列出启动参数 | 行为控制项 | 默认关闭，与 `-p` 互斥 |
| `-a`、`--show-all-subprocesses-output` | 显示全部子进程输出 | 行为控制项 | 默认沿用各进程的输出配置 |
| `--launch-prefix` | 为可执行文件添加命令前缀 | 输入字符串 | 默认无前缀，含空格时加引号 |
| `--launch-prefix-filter` | 按可执行文件名筛选前缀适用范围 | 输入正则表达式 | 默认匹配全部，须配合 `--launch-prefix` |

<a id="sec-3-2"></a>

### 3.2 使用已安装的相机清单

```bash
# 同时启动机械臂、夹爪和清单中启用的相机
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  enable_usb_camera:=true
```

<a id="sec-3-3"></a>

### 3.3 使用现场配置

直接读取源码 YAML 无需重新构建。按是否使用相机选择一条命令。未显式指定的配置沿用[表 6](#table-6)中的默认值。

```bash
# 使用工作区中的配置同时启动两个驱动
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  arm_config:=src/rm_driver/config/rm_75_config.yaml \
  gripper_config_file:=src/unitree_gripper/config/gripper.yaml
```

```bash
# 使用源码中的机械臂、夹爪和相机配置
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  arm_config:=src/rm_driver/config/rm_75_config.yaml \
  gripper_config_file:=src/unitree_gripper/config/gripper.yaml \
  enable_usb_camera:=true \
  cameras_config:=src/robot_control_bringup/config/usb_cameras.yaml
```

<a id="sec-3-4"></a>

### 3.4 兼容旧版单相机

旧订阅端仍使用 `/usb_camera/image_raw/compressed` 和 `/usb_camera/timestamp_status` 时，使用[单相机参数文件](../usb_camera/config/usb_camera.yaml)，先核对端口和 `frame_id`。

```bash
# 保留旧版单相机话题和坐标系
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  enable_usb_camera:=true \
  camera_config:=src/usb_camera/config/usb_camera.yaml
```

<a id="sec-4"></a>

## 4 检查运行状态与接口

启动后，终端按节点打印一次发布话题和服务的名称、类型及数量，省略 ROS 日志、参数事件和参数管理服务。接口发现最多等待 10 秒，超时后打印已发现的部分。接口存在不代表已有数据，仍可用下方命令检查。

保持启动终端运行，另开 Bash 终端进入工作区根目录。

```bash
# 加载工作区环境
source \
  install/setup.bash

# 查看机械臂节点的接口
ros2 node info \
  /rm_driver
```

<a id="table-7"></a>

表 7 机械臂节点查询参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 节点名 | 选择要查询的节点 | 输入字符串 | 必填，本例为 `/rm_driver` |
| `--include-hidden` | 包含隐藏话题、服务和动作 | 行为控制项 | 默认隐藏 |
| `--no-daemon` | 直接查询，不使用守护进程 | 行为控制项 | 默认允许使用守护进程 |
| `--spin-time` | 直接查询时等待发现节点 | 输入秒数 | 默认 `0.5`，浮点数 |
| `-s`、`--use-sim-time` | 使用仿真时间 | 行为控制项 | 默认关闭 |

确认节点可见后，检查 `/rm_driver/udp_feedback_valid` 是否持续发布 `true`。无新反馈时检查控制器与主机的 UDP 配置。夹爪有有效反馈时发布 `/motion_control/gripper_state`。

使用清单时，每台相机的节点名为 `/usb_camera/<名称>/usb_camera_node`，图像和时间戳话题同样带名称。[表 9](#table-9)以 `wrist` 为例，检查其他实例时换成对应名称。表中只列出 MoveJ 和 MoveL 的命令结果话题。图像检查方法见[相机文档](../usb_camera/README.md#161-检查运行中的相机)。

<a id="table-8"></a>

表 8 提供的服务

| **ROS 2 服务** | **描述** | **类型** |
| --- | --- | --- |
| `/rm_driver/guarded_movej_inside` | 在指定空间边界约束下执行 RM75 七轴关节运动。 | `rm_ros_interfaces/srv/GuardedMoveJ` |
| `/robot_control/emergency_stop` | 立即停止当前机械臂轨迹，保持关节上电。 | `std_srvs/srv/Trigger` |
| `/robot_control/return_home` | 以 20% 速度回到控制器保存的初始位姿。收到到位事件且各轴误差在 0.1° 内时返回成功，超时为 120 秒。 | `std_srvs/srv/Trigger` |
| `/robot_control/set_initial_pose` | 读取当前实测关节角并保存到机械臂控制器，作为新的初始位姿。 | `std_srvs/srv/Trigger` |

<a id="table-9"></a>

表 9 发布的话题

| **ROS 2 话题** | **描述** | **类型** |
| --- | --- | --- |
| `/joint_states` | 七个关节的实测角度，单位 rad。 | `sensor_msgs/msg/JointState` |
| `/rm_driver/udp_arm_position` | 末端位置与四元数姿态。 | `geometry_msgs/msg/Pose` |
| `/rm_driver/udp_joint_pose_euler` | 末端位置与欧拉角姿态。 | `rm_ros_interfaces/msg/Jointposeeuler` |
| `/rm_driver/udp_feedback_valid` | 收到有效 UDP 反馈时发布 true，无新反馈时停止发布。 | `std_msgs/msg/Bool` |
| `/rm_driver/udp_joint_speed` | 各关节速度，默认开启上报。 | `rm_ros_interfaces/msg/Jointspeed` |
| `/rm_driver/udp_joint_current` | 各关节电流。 | `rm_ros_interfaces/msg/Jointcurrent` |
| `/rm_driver/udp_joint_voltage` | 各关节电压。 | `rm_ros_interfaces/msg/Jointvoltage` |
| `/rm_driver/udp_joint_temperature` | 各关节温度。 | `rm_ros_interfaces/msg/Jointtemperature` |
| `/rm_driver/udp_joint_en_flag` | 各关节使能状态。 | `rm_ros_interfaces/msg/Jointenflag` |
| `/rm_driver/udp_joint_error_code` | 各关节错误码。 | `rm_ros_interfaces/msg/Jointerrorcode` |
| `/rm_driver/udp_rm_err` | 机械臂错误信息。 | `rm_ros_interfaces/msg/Rmerr` |
| `/rm_driver/udp_arm_coordinate` | 力传感器数据的参考坐标系编号。 | `std_msgs/msg/UInt16` |
| `/rm_driver/udp_six_force` | 六维力传感器的原始力与力矩。 | `rm_ros_interfaces/msg/Sixforce` |
| `/rm_driver/udp_six_zero_force` | 六维力传感器在参考坐标系下的力与力矩。 | `rm_ros_interfaces/msg/Sixforce` |
| `/rm_driver/udp_one_force` | 一维力传感器的原始力。 | `rm_ros_interfaces/msg/Sixforce` |
| `/rm_driver/udp_one_zero_force` | 一维力传感器在参考坐标系下的力。 | `rm_ros_interfaces/msg/Sixforce` |
| `/rm_driver/udp_hand_status` | 灵巧手状态，默认关闭上报。 | `rm_ros_interfaces/msg/Handstatus` |
| `/rm_driver/udp_rm_plus_base` | 末端设备基础信息，默认关闭上报。 | `rm_ros_interfaces/msg/Rmplusbase` |
| `/rm_driver/udp_rm_plus_state` | 末端设备实时状态，默认关闭上报。 | `rm_ros_interfaces/msg/Rmplusstate` |
| `/rm_driver/udp_lift_state` | 升降轴状态，默认关闭上报。 | `rm_ros_interfaces/msg/Udpliftstate` |
| `/rm_driver/udp_expand_state` | 扩展轴状态，默认关闭上报。 | `rm_ros_interfaces/msg/Udpexpandstate` |
| `/rm_driver/udp_arm_current_status` | 机械臂运行状态，默认关闭上报。 | `rm_ros_interfaces/msg/Armcurrentstatus` |
| `/rm_driver/udp_aloha_state` | ALOHA 状态，默认关闭上报。 | `rm_ros_interfaces/msg/Alohastate` |
| `/rm_driver/movej_result` | 处理 MoveJ 关节运动命令后发布的结果。 | `std_msgs/msg/Bool` |
| `/rm_driver/movel_result` | 处理 MoveL 直线运动命令后发布的结果。 | `std_msgs/msg/Bool` |
| `/motion_control/gripper_feedback` | 在线侧平均开度和左右反馈代次。 | `rm_ros_interfaces/msg/Dex1Opening` |
| `/motion_control/gripper_state` | 在线夹爪电机的实测平均开度，0.0 全闭、1.0 全开。控制循环默认 50 Hz，有有效反馈时发布。 | `std_msgs/msg/Float32` |
| `/usb_camera/wrist/timestamp_status` | 每帧的时间戳来源和有效性。 | `usb_camera/msg/TimestampStatus` |
| `/usb_camera/wrist/image_raw/compressed` | 相机原生 JPEG 帧，默认 1920×1080、30 FPS。`format` 为 `jpeg`，`data` 为相机帧的原始字节。 | `sensor_msgs/msg/CompressedImage` |

<a id="table-10"></a>

表 10 订阅的话题

| **ROS 2 话题** | **描述** | **类型** |
| --- | --- | --- |
| `/rm_driver/get_realtime_push_cmd` | 查询实时上报配置。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_realtime_push_cmd` | 设置实时上报配置。 | `rm_ros_interfaces/msg/Setrealtimepush` |
| `/rm_driver/movej_cmd` | 按目标关节角执行关节运动。 | `rm_ros_interfaces/msg/Movej` |
| `/rm_driver/movel_cmd` | 执行末端直线运动。 | `rm_ros_interfaces/msg/Movel` |
| `/rm_driver/movel_offset_cmd` | 按位姿偏移量执行直线运动。 | `rm_ros_interfaces/msg/Moveloffset` |
| `/rm_driver/movec_cmd` | 执行圆弧运动。 | `rm_ros_interfaces/msg/Movec` |
| `/rm_driver/movej_canfd_cmd` | 透传目标关节位置。 | `rm_ros_interfaces/msg/Jointpos` |
| `/rm_driver/movej_canfd_custom_cmd` | 透传自定义关节位置指令。 | `rm_ros_interfaces/msg/Jointposcustom` |
| `/rm_driver/movep_canfd_cmd` | 透传目标末端位姿。 | `rm_ros_interfaces/msg/Cartepos` |
| `/rm_driver/movep_canfd_custom_cmd` | 透传自定义末端位姿指令。 | `rm_ros_interfaces/msg/Carteposcustom` |
| `/rm_driver/movej_p_cmd` | 按目标末端位姿执行关节运动。 | `rm_ros_interfaces/msg/Movejp` |
| `/rm_driver/move_stop_cmd` | 停止运动。 | `std_msgs/msg/Empty` |
| `/rm_driver/emergency_stop_cmd` | 设置急停状态。 | `rm_ros_interfaces/msg/Stop` |
| `/rm_driver/pause_cmd` | 暂停运动。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_arm_continue_cmd` | 继续运动。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_joint_teach_cmd` | 启动关节示教。 | `rm_ros_interfaces/msg/Jointteach` |
| `/rm_driver/set_pos_teach_cmd` | 启动位置示教。 | `rm_ros_interfaces/msg/Posteach` |
| `/rm_driver/set_ort_teach_cmd` | 启动姿态示教。 | `rm_ros_interfaces/msg/Ortteach` |
| `/rm_driver/set_stop_teach_cmd` | 停止示教。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_arm_software_version_cmd` | 查询机械臂软件版本。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_robot_info_cmd` | 查询机械臂型号等信息。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_joint_software_version_cmd` | 查询关节软件版本。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_tool_software_version_cmd` | 查询末端接口板软件版本。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_flowchart_program_run_state_cmd` | 查询流程图程序运行状态。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_trajectory_file_list_cmd` | 查询轨迹文件列表。 | `rm_ros_interfaces/msg/Gettrajectorylist` |
| `/rm_driver/set_run_trajectory_cmd` | 运行指定轨迹。 | `std_msgs/msg/String` |
| `/rm_driver/delete_trajectory_file_cmd` | 删除轨迹文件。 | `std_msgs/msg/String` |
| `/rm_driver/save_trajectory_file_cmd` | 保存轨迹文件。 | `std_msgs/msg/String` |
| `/rm_driver/set_controller_rs485_mode_cmd` | 设置控制器 RS485 模式。 | `rm_ros_interfaces/msg/RS485params` |
| `/rm_driver/add_modbus_tcp_master_cmd` | 添加 Modbus TCP 主站配置（控制器类型为 4）。 | `rm_ros_interfaces/msg/Modbustcpmasterinfo` |
| `/rm_driver/update_modbus_tcp_master_cmd` | 更新 Modbus TCP 主站配置（控制器类型为 4）。 | `rm_ros_interfaces/msg/Modbustcpmasterupdata` |
| `/rm_driver/delete_modbus_tcp_master_cmd` | 删除 Modbus TCP 主站配置（控制器类型为 4）。 | `rm_ros_interfaces/msg/Mastername` |
| `/rm_driver/get_modbus_tcp_master_cmd` | 查询指定 Modbus TCP 主站配置（控制器类型为 4）。 | `rm_ros_interfaces/msg/Mastername` |
| `/rm_driver/get_modbus_tcp_master_list_cmd` | 查询 Modbus TCP 主站列表（控制器类型为 4）。 | `rm_ros_interfaces/msg/Getmodbustcpmasterlist` |
| `/rm_driver/get_controller_rs485_mode_cmd` | 查询控制器 RS485 模式（控制器类型为 4）。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_tool_rs485_mode_cmd` | 设置末端 RS485 模式（控制器类型为 4）。 | `rm_ros_interfaces/msg/RS485params` |
| `/rm_driver/get_tool_rs485_mode_cmd` | 查询末端 RS485 模式（控制器类型为 4）。 | `std_msgs/msg/Empty` |
| `/rm_driver/close_controller_rtu_modbus_cmd` | 关闭控制器 Modbus RTU 模式（控制器类型非 4）。 | `std_msgs/msg/UInt16` |
| `/rm_driver/set_controller_tcp_mode_cmd` | 设置控制器 Modbus TCP 模式（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpmasterinfo` |
| `/rm_driver/close_controller_tcp_modbus_cmd` | 关闭控制器 Modbus TCP 模式（控制器类型非 4）。 | `std_msgs/msg/Empty` |
| `/rm_driver/read_modbus_rtu_coils_cmd` | 通过 Modbus RTU 读取线圈（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtureadparams` |
| `/rm_driver/write_modbus_rtu_coils_cmd` | 通过 Modbus RTU 写入线圈（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtuwriteparams` |
| `/rm_driver/read_modbus_rtu_input_status_cmd` | 通过 Modbus RTU 读取离散输入（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtureadparams` |
| `/rm_driver/read_modbus_rtu_holding_registers_cmd` | 通过 Modbus RTU 读取保持寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtureadparams` |
| `/rm_driver/write_modbus_rtu_registers_cmd` | 通过 Modbus RTU 写入寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtuwriteparams` |
| `/rm_driver/read_modbus_rtu_input_registers_cmd` | 通过 Modbus RTU 读取输入寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbusrtureadparams` |
| `/rm_driver/read_modbus_tcp_coils_cmd` | 通过 Modbus TCP 读取线圈（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpreadparams` |
| `/rm_driver/write_modbus_tcp_coils_cmd` | 通过 Modbus TCP 写入线圈（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpwriteparams` |
| `/rm_driver/read_modbus_tcp_input_status_cmd` | 通过 Modbus TCP 读取离散输入（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpreadparams` |
| `/rm_driver/read_modbus_tcp_holding_registers_cmd` | 通过 Modbus TCP 读取保持寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpreadparams` |
| `/rm_driver/write_modbus_tcp_registers_cmd` | 通过 Modbus TCP 写入寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpwriteparams` |
| `/rm_driver/read_modbus_tcp_input_registers_cmd` | 通过 Modbus TCP 读取输入寄存器（控制器类型非 4）。 | `rm_ros_interfaces/msg/Modbustcpreadparams` |
| `/rm_driver/send_project_cmd` | 发送工程文件（控制器类型非 4）。 | `rm_ros_interfaces/msg/Sendproject` |
| `/rm_driver/get_program_run_state_cmd` | 查询程序运行状态（控制器类型非 4）。 | `std_msgs/msg/Empty` |
| `/rm_driver/start_force_position_move_cmd` | 启动力位混合透传。 | `std_msgs/msg/Empty` |
| `/rm_driver/stop_force_position_move_cmd` | 停止力位混合透传。 | `std_msgs/msg/Empty` |
| `/rm_driver/force_position_move_joint_cmd` | 发送关节力位混合透传指令。 | `rm_ros_interfaces/msg/Forcepositionmovejoint` |
| `/rm_driver/force_position_move_pose_cmd` | 发送位姿力位混合透传指令。 | `rm_ros_interfaces/msg/Forcepositionmovepose` |
| `/rm_driver/force_position_move_cmd` | 发送力位混合透传指令。 | `rm_ros_interfaces/msg/Forcepositionmove` |
| `/rm_driver/set_force_postion_cmd` | 设置力位混合控制。 | `rm_ros_interfaces/msg/Setforceposition` |
| `/rm_driver/stop_force_postion_cmd` | 停止力位混合控制。 | `std_msgs/msg/Empty` |
| `/rm_driver/change_work_frame_cmd` | 切换工作坐标系。 | `std_msgs/msg/String` |
| `/rm_driver/change_tool_frame_cmd` | 切换工具坐标系。 | `std_msgs/msg/String` |
| `/rm_driver/get_curr_workFrame_cmd` | 查询当前工作坐标系。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_current_tool_frame_cmd` | 查询当前工具坐标系。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_all_tool_frame_cmd` | 查询全部工具坐标系。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_all_work_frame_cmd` | 查询全部工作坐标系。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_tool_voltage_cmd` | 设置末端供电电压。 | `std_msgs/msg/UInt16` |
| `/rm_driver/set_joint_err_clear_cmd` | 清除指定关节错误。 | `rm_ros_interfaces/msg/Jointerrclear` |
| `/rm_driver/set_gripper_pick_on_cmd` | 控制机械臂末端夹爪持续夹取。 | `rm_ros_interfaces/msg/Gripperpick` |
| `/rm_driver/set_gripper_pick_cmd` | 控制机械臂末端夹爪夹取。 | `rm_ros_interfaces/msg/Gripperpick` |
| `/rm_driver/set_gripper_position_cmd` | 设置机械臂末端夹爪位置。 | `rm_ros_interfaces/msg/Gripperset` |
| `/rm_driver/set_hand_posture_cmd` | 设置灵巧手姿态。 | `rm_ros_interfaces/msg/Handposture` |
| `/rm_driver/set_hand_seq_cmd` | 执行灵巧手动作序列。 | `rm_ros_interfaces/msg/Handseq` |
| `/rm_driver/set_hand_angle_cmd` | 设置灵巧手各自由度角度。 | `rm_ros_interfaces/msg/Handangle` |
| `/rm_driver/set_hand_speed_cmd` | 设置灵巧手速度。 | `rm_ros_interfaces/msg/Handspeed` |
| `/rm_driver/set_hand_force_cmd` | 设置灵巧手力度。 | `rm_ros_interfaces/msg/Handforce` |
| `/rm_driver/set_hand_follow_angle_cmd` | 设置灵巧手跟随角度。 | `rm_ros_interfaces/msg/Handangle` |
| `/rm_driver/set_hand_follow_pos_cmd` | 设置灵巧手跟随位置。 | `rm_ros_interfaces/msg/Handangle` |
| `/rm_driver/set_lift_speed_cmd` | 设置升降轴速度。 | `rm_ros_interfaces/msg/Liftspeed` |
| `/rm_driver/set_lift_height_cmd` | 设置升降轴高度。 | `rm_ros_interfaces/msg/Liftheight` |
| `/rm_driver/get_lift_state_cmd` | 查询升降轴状态。 | `std_msgs/msg/Empty` |
| `/rm_driver/set_expand_speed_cmd` | 设置扩展轴速度。 | `std_msgs/msg/Int32` |
| `/rm_driver/set_expand_pos_cmd` | 设置扩展轴目标位置。 | `rm_ros_interfaces/msg/Expandpos` |
| `/rm_driver/get_expand_state_cmd` | 查询扩展轴状态。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_current_arm_state_cmd` | 查询当前机械臂状态。 | `std_msgs/msg/Empty` |
| `/rm_driver/clear_force_data_cmd` | 将力传感器数据清零。 | `std_msgs/msg/Empty` |
| `/rm_driver/get_force_data_cmd` | 查询力传感器数据。 | `std_msgs/msg/Empty` |
| `/rm_driver/clear_system_err_cmd` | 清除系统错误。 | `std_msgs/msg/Empty` |
| `/motion_control/gripper_target` | 设置 Dex1-1 目标开度，附带最新 gripper_feedback 的左右代次。 | `rm_ros_interfaces/msg/Dex1Opening` |
| `/motion_control/gripper_command` | 旧版开度命令，默认关闭。启用 enable_legacy_command 后无法校验消息代次。 | `std_msgs/msg/Float32` |

<a id="appendix"></a>

## 附录

<a id="table-index"></a>

### 表格名录

- [表 1 工作区环境加载参数](#table-1)
- [表 2 工作区构建参数](#table-2)
- [表 3 机械臂与夹爪连接配置](#table-3)
- [表 4 相机端口查询参数](#table-4)
- [表 5 USB 相机清单配置](#table-5)
- [表 6 组合启动命令与参数](#table-6)
- [表 7 机械臂节点查询参数](#table-7)
- [表 8 提供的服务](#table-8)
- [表 9 发布的话题](#table-9)
- [表 10 订阅的话题](#table-10)
