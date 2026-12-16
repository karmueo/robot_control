# 一键启动 RM75 机械臂与 Dex1-1 夹爪

在 Ubuntu 22.04（AArch64）、ROS 2 Humble 主机上，使用一个启动文件同时运行机械臂和夹爪驱动，并可同时开启末端 USB 相机。以下命令均从工作区根目录执行。已构建工作区的用户可直接从第 2 节开始。[组合启动文件](launch/rm75_dex1.launch.py)

## 1 首次构建

先按夹爪文档准备串口和 Motor SDK 的构建依赖，再在已加载 ROS 2 Humble 环境的终端执行以下命令。[夹爪依赖与准备步骤](../unitree_gripper/README.md#首次准备与构建)

```bash
# 构建组合启动包及其工作区依赖
colcon build \
  --packages-up-to robot_control_bringup
```

**表 1　工作区构建参数**

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--packages-up-to` | 构建指定包及其依赖 | 输入包名 | 可指定一个或多个包；省略时默认构建工作区中的所有包 |

## 2 一键启动

确认主机能访问机械臂控制器，且控制器能向 `udp_ip` 指定的主机地址发送状态反馈。确认当前用户可读写夹爪串口。启动前先关闭占用同一串口的夹爪节点和旧版服务 `dex1_1_gripper_server`。核对以下配置，默认值与现场一致时即可直接启动。[机械臂默认配置](../rm_driver/config/rm_75_config.yaml) · [夹爪默认配置](../unitree_gripper/config/gripper.yaml)

**表 2　机械臂与夹爪连接配置**

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `arm_ip` | 机械臂控制器的 IP | 输入地址 | `10.6.6.50` |
| `tcp_port` | 控制器的 TCP 连接端口 | 输入端口号 | `8080` |
| `udp_ip` | 主机接收机械臂状态反馈的 IP | 输入地址 | `10.6.6.183` |
| `udp_port` | 主机接收状态反馈的 UDP 端口 | 输入端口号 | `8089` |
| `serial_ports` | 夹爪使用的本机串口 | 输入设备路径列表 | `[]` 表示自动发现；可填写实际的 `/dev/serial/by-id/…` 路径 |

```bash
# 在当前 Bash 终端加载已构建的工作区及其底层环境
source \
  install/setup.bash
```

**表 3　工作区环境加载参数**

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 脚本路径 | 在当前终端加载环境 | 输入文件 | 必填，此处为工作区的 `install/setup.bash` |

```bash
# 使用随包配置同时启动两个驱动
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py
```

组合启动会启用控制器当前配置的长方体电子围栏，模式为墙内、整臂。请先在 `10.6.6.50` 示教端的「机械臂配置 → 电子围栏」应用现场边界。RM75 第三代控制器的规划和控制固件须为 V1.6.7 或以上。机械臂驱动会在开放运动接口前回读确认，围栏配置无效、使能失败或回读不一致时，组合启动会退出。[睿尔曼电子围栏设置](https://develop.realman-robotics.com/robot/teachingPendant/setting/#电子围栏) · [固件版本说明](https://develop.realman-robotics.com/robot/releaseNotes/releaseNotes/#v-1-6-7)

需要同时开启末端 USB 相机时，使用以下命令。相机默认使用 `4.2` 物理端口，以 `1920×1080@30` 采集，并在 `/usb_camera/image_raw/compressed` 发布 `sensor_msgs/msg/CompressedImage` 原生 JPEG。启动用户需有该视频节点的读写权限。[相机配置与使用说明](../usb_camera/README.md)

```bash
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  enable_usb_camera:=true
```

组合启动默认读取已安装的相机包配置，与当前目录无关。使用其他配置时，在上面的命令末尾加入 `camera_config:=/path/to/camera.yaml`，并把路径换成实际文件。[USB 相机 README 表 3 `usb_camera.yaml` 配置参数](../usb_camera/README.md#12-配置相机)

**表 4　组合启动命令与参数**

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 包名 | 定位启动包 | 输入包名 | 本例为 `robot_control_bringup` |
| 启动文件 | 选择组合启动入口 | 输入文件名 | 本例为 `rm75_dex1.launch.py` |
| `arm_config` | 指定机械臂 ROS 参数文件 | 输入 YAML 文件 | 默认使用已安装的 `rm_driver/config/rm_75_config.yaml` |
| `gripper_config_file` | 指定夹爪 ROS 参数文件 | 输入 YAML 文件 | 默认使用已安装的 `unitree_gripper/config/gripper.yaml` |
| `gripper_network_interface` | 兼容旧版网卡参数，已弃用 | 输入字符串 | 默认空字符串；传入非空值会提示迁移，串口仍由 `serial_ports` 决定 |
| `enable_usb_camera` | 同时启动末端 USB 相机 | `true` 或 `false` | 默认 `false` |
| `camera_config` | 指定末端 USB 相机参数文件，开启相机时读取 | 输入 YAML 文件 | 默认使用已安装的 `usb_camera/config/usb_camera.yaml`。显式传入的相对路径以当前目录为准。 |

各设备的日志显示在当前终端。按 `Ctrl+C` 可停止整组。任一已启动的设备进程退出时，组合启动也会结束。[机械臂启动文件](../rm_driver/launch/rm_75_driver.launch.py) · [夹爪启动文件](../unitree_gripper/launch/gripper.launch.py)

设备连接成功后，两个驱动提供以下业务接口。表中 RM75 的默认反馈话题在收到新的有效 UDP 数据时发布。

**表 5　提供的服务**

| ROS 2 服务 | 描述 | 类型 |
| --- | --- | --- |
| `/rm_driver/guarded_movej_inside` | 在指定空间边界约束下执行 RM75 七轴关节运动。 | `rm_ros_interfaces/srv/GuardedMoveJ` |
| `/robot_control/emergency_stop` | 立即停止当前机械臂轨迹，保持关节上电。 | `std_srvs/srv/Trigger` |
| `/robot_control/return_home` | 以 20% 速度回到控制器保存的初始位姿。收到到位事件且各轴误差在 0.1° 内时返回成功，超时为 120 秒。 | `std_srvs/srv/Trigger` |
| `/robot_control/set_initial_pose` | 读取当前实测关节角并保存到机械臂控制器，作为新的初始位姿。 | `std_srvs/srv/Trigger` |

**表 6　发布的话题**

<table>
  <thead>
    <tr><th>ROS 2 话题</th><th>描述</th><th>类型</th></tr>
  </thead>
  <tbody>
    <tr><th colspan="3" align="center">机械臂话题</th></tr>
    <tr><td><code>/joint_states</code></td><td>七个关节的实测角度，单位 rad。</td><td><code>sensor_msgs/msg/JointState</code></td></tr>
    <tr><td><code>/rm_driver/udp_arm_position</code></td><td>末端位置与四元数姿态。</td><td><code>geometry_msgs/msg/Pose</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_pose_euler</code></td><td>末端位置与欧拉角姿态。</td><td><code>rm_ros_interfaces/msg/Jointposeeuler</code></td></tr>
    <tr><td><code>/rm_driver/udp_feedback_valid</code></td><td>收到有效 UDP 反馈时发布 true，无新反馈时停止发布。</td><td><code>std_msgs/msg/Bool</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_speed</code></td><td>各关节速度，默认开启上报。</td><td><code>rm_ros_interfaces/msg/Jointspeed</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_current</code></td><td>各关节电流。</td><td><code>rm_ros_interfaces/msg/Jointcurrent</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_voltage</code></td><td>各关节电压。</td><td><code>rm_ros_interfaces/msg/Jointvoltage</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_temperature</code></td><td>各关节温度。</td><td><code>rm_ros_interfaces/msg/Jointtemperature</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_en_flag</code></td><td>各关节使能状态。</td><td><code>rm_ros_interfaces/msg/Jointenflag</code></td></tr>
    <tr><td><code>/rm_driver/udp_joint_error_code</code></td><td>各关节错误码。</td><td><code>rm_ros_interfaces/msg/Jointerrorcode</code></td></tr>
    <tr><td><code>/rm_driver/udp_rm_err</code></td><td>机械臂错误信息。</td><td><code>rm_ros_interfaces/msg/Rmerr</code></td></tr>
    <tr><td><code>/rm_driver/udp_arm_coordinate</code></td><td>力传感器数据的参考坐标系编号。</td><td><code>std_msgs/msg/UInt16</code></td></tr>
    <tr><td><code>/rm_driver/udp_six_force</code></td><td>六维力传感器的原始力与力矩。</td><td><code>rm_ros_interfaces/msg/Sixforce</code></td></tr>
    <tr><td><code>/rm_driver/udp_six_zero_force</code></td><td>六维力传感器在参考坐标系下的力与力矩。</td><td><code>rm_ros_interfaces/msg/Sixforce</code></td></tr>
    <tr><td><code>/rm_driver/udp_one_force</code></td><td>一维力传感器的原始力。</td><td><code>rm_ros_interfaces/msg/Sixforce</code></td></tr>
    <tr><td><code>/rm_driver/udp_one_zero_force</code></td><td>一维力传感器在参考坐标系下的力。</td><td><code>rm_ros_interfaces/msg/Sixforce</code></td></tr>
    <tr><td><code>/rm_driver/udp_hand_status</code></td><td>灵巧手状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Handstatus</code></td></tr>
    <tr><td><code>/rm_driver/udp_rm_plus_base</code></td><td>末端设备基础信息，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Rmplusbase</code></td></tr>
    <tr><td><code>/rm_driver/udp_rm_plus_state</code></td><td>末端设备实时状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Rmplusstate</code></td></tr>
    <tr><td><code>/rm_driver/udp_lift_state</code></td><td>升降轴状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Udpliftstate</code></td></tr>
    <tr><td><code>/rm_driver/udp_expand_state</code></td><td>扩展轴状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Udpexpandstate</code></td></tr>
    <tr><td><code>/rm_driver/udp_arm_current_status</code></td><td>机械臂运行状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Armcurrentstatus</code></td></tr>
    <tr><td><code>/rm_driver/udp_aloha_state</code></td><td>ALOHA 状态，默认关闭上报。</td><td><code>rm_ros_interfaces/msg/Alohastate</code></td></tr>
    <tr><td><code>/rm_driver/movej_result</code></td><td>处理 MoveJ 关节运动命令后发布的结果。</td><td><code>std_msgs/msg/Bool</code></td></tr>
    <tr><td><code>/rm_driver/movel_result</code></td><td>处理 MoveL 直线运动命令后发布的结果。</td><td><code>std_msgs/msg/Bool</code></td></tr>
    <tr><th colspan="3" align="center">夹爪话题</th></tr>
    <tr><td><code>/motion_control/gripper_feedback</code></td><td>在线侧平均开度和左右反馈代次。</td><td><code>rm_ros_interfaces/msg/Dex1Opening</code></td></tr>
    <tr><td><code>/motion_control/gripper_state</code></td><td>在线夹爪电机的实测平均开度，0.0 全闭、1.0 全开。控制循环默认 50 Hz，有有效反馈时发布。</td><td><code>std_msgs/msg/Float32</code></td></tr>
    <tr><th colspan="3" align="center">末端 USB 相机话题（<code>enable_usb_camera:=true</code> 时发布）</th></tr>
    <tr><td><code>/usb_camera/image_raw/compressed</code></td><td>相机原生 JPEG 帧，默认 1920×1080、30 FPS。<code>format</code> 为 <code>jpeg</code>，<code>data</code> 为相机帧的原始字节。</td><td><code>sensor_msgs/msg/CompressedImage</code></td></tr>
  </tbody>
</table>

表 6 中的命令结果话题列举了 MoveJ 和 MoveL。运行 `ros2 node info /rm_driver` 可查看当前机械臂驱动的完整接口列表。

**表 7　订阅的话题**

<table>
  <thead>
    <tr><th>ROS 2 话题</th><th>描述</th><th>类型</th></tr>
  </thead>
  <tbody>
    <tr><th colspan="3" align="center">机械臂话题</th></tr>
    <tr><td><code>/rm_driver/get_realtime_push_cmd</code></td><td>查询实时上报配置。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_realtime_push_cmd</code></td><td>设置实时上报配置。</td><td><code>rm_ros_interfaces/msg/Setrealtimepush</code></td></tr>
    <tr><td><code>/rm_driver/movej_cmd</code></td><td>按目标关节角执行关节运动。</td><td><code>rm_ros_interfaces/msg/Movej</code></td></tr>
    <tr><td><code>/rm_driver/movel_cmd</code></td><td>执行末端直线运动。</td><td><code>rm_ros_interfaces/msg/Movel</code></td></tr>
    <tr><td><code>/rm_driver/movel_offset_cmd</code></td><td>按位姿偏移量执行直线运动。</td><td><code>rm_ros_interfaces/msg/Moveloffset</code></td></tr>
    <tr><td><code>/rm_driver/movec_cmd</code></td><td>执行圆弧运动。</td><td><code>rm_ros_interfaces/msg/Movec</code></td></tr>
    <tr><td><code>/rm_driver/movej_canfd_cmd</code></td><td>透传目标关节位置。</td><td><code>rm_ros_interfaces/msg/Jointpos</code></td></tr>
    <tr><td><code>/rm_driver/movej_canfd_custom_cmd</code></td><td>透传自定义关节位置指令。</td><td><code>rm_ros_interfaces/msg/Jointposcustom</code></td></tr>
    <tr><td><code>/rm_driver/movep_canfd_cmd</code></td><td>透传目标末端位姿。</td><td><code>rm_ros_interfaces/msg/Cartepos</code></td></tr>
    <tr><td><code>/rm_driver/movep_canfd_custom_cmd</code></td><td>透传自定义末端位姿指令。</td><td><code>rm_ros_interfaces/msg/Carteposcustom</code></td></tr>
    <tr><td><code>/rm_driver/movej_p_cmd</code></td><td>按目标末端位姿执行关节运动。</td><td><code>rm_ros_interfaces/msg/Movejp</code></td></tr>
    <tr><td><code>/rm_driver/move_stop_cmd</code></td><td>停止运动。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/emergency_stop_cmd</code></td><td>设置急停状态。</td><td><code>rm_ros_interfaces/msg/Stop</code></td></tr>
    <tr><td><code>/rm_driver/pause_cmd</code></td><td>暂停运动。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_arm_continue_cmd</code></td><td>继续运动。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_joint_teach_cmd</code></td><td>启动关节示教。</td><td><code>rm_ros_interfaces/msg/Jointteach</code></td></tr>
    <tr><td><code>/rm_driver/set_pos_teach_cmd</code></td><td>启动位置示教。</td><td><code>rm_ros_interfaces/msg/Posteach</code></td></tr>
    <tr><td><code>/rm_driver/set_ort_teach_cmd</code></td><td>启动姿态示教。</td><td><code>rm_ros_interfaces/msg/Ortteach</code></td></tr>
    <tr><td><code>/rm_driver/set_stop_teach_cmd</code></td><td>停止示教。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_arm_software_version_cmd</code></td><td>查询机械臂软件版本。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_robot_info_cmd</code></td><td>查询机械臂型号等信息。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_joint_software_version_cmd</code></td><td>查询关节软件版本。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_tool_software_version_cmd</code></td><td>查询末端接口板软件版本。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_flowchart_program_run_state_cmd</code></td><td>查询流程图程序运行状态。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_trajectory_file_list_cmd</code></td><td>查询轨迹文件列表。</td><td><code>rm_ros_interfaces/msg/Gettrajectorylist</code></td></tr>
    <tr><td><code>/rm_driver/set_run_trajectory_cmd</code></td><td>运行指定轨迹。</td><td><code>std_msgs/msg/String</code></td></tr>
    <tr><td><code>/rm_driver/delete_trajectory_file_cmd</code></td><td>删除轨迹文件。</td><td><code>std_msgs/msg/String</code></td></tr>
    <tr><td><code>/rm_driver/save_trajectory_file_cmd</code></td><td>保存轨迹文件。</td><td><code>std_msgs/msg/String</code></td></tr>
    <tr><td><code>/rm_driver/set_controller_rs485_mode_cmd</code></td><td>设置控制器 RS485 模式。</td><td><code>rm_ros_interfaces/msg/RS485params</code></td></tr>
    <tr><td><code>/rm_driver/add_modbus_tcp_master_cmd</code></td><td>添加 Modbus TCP 主站配置（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpmasterinfo</code></td></tr>
    <tr><td><code>/rm_driver/update_modbus_tcp_master_cmd</code></td><td>更新 Modbus TCP 主站配置（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpmasterupdata</code></td></tr>
    <tr><td><code>/rm_driver/delete_modbus_tcp_master_cmd</code></td><td>删除 Modbus TCP 主站配置（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/Mastername</code></td></tr>
    <tr><td><code>/rm_driver/get_modbus_tcp_master_cmd</code></td><td>查询指定 Modbus TCP 主站配置（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/Mastername</code></td></tr>
    <tr><td><code>/rm_driver/get_modbus_tcp_master_list_cmd</code></td><td>查询 Modbus TCP 主站列表（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/Getmodbustcpmasterlist</code></td></tr>
    <tr><td><code>/rm_driver/get_controller_rs485_mode_cmd</code></td><td>查询控制器 RS485 模式（控制器类型为 4）。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_tool_rs485_mode_cmd</code></td><td>设置末端 RS485 模式（控制器类型为 4）。</td><td><code>rm_ros_interfaces/msg/RS485params</code></td></tr>
    <tr><td><code>/rm_driver/get_tool_rs485_mode_cmd</code></td><td>查询末端 RS485 模式（控制器类型为 4）。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/close_controller_rtu_modbus_cmd</code></td><td>关闭控制器 Modbus RTU 模式（控制器类型非 4）。</td><td><code>std_msgs/msg/UInt16</code></td></tr>
    <tr><td><code>/rm_driver/set_controller_tcp_mode_cmd</code></td><td>设置控制器 Modbus TCP 模式（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpmasterinfo</code></td></tr>
    <tr><td><code>/rm_driver/close_controller_tcp_modbus_cmd</code></td><td>关闭控制器 Modbus TCP 模式（控制器类型非 4）。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_rtu_coils_cmd</code></td><td>通过 Modbus RTU 读取线圈（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtureadparams</code></td></tr>
    <tr><td><code>/rm_driver/write_modbus_rtu_coils_cmd</code></td><td>通过 Modbus RTU 写入线圈（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtuwriteparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_rtu_input_status_cmd</code></td><td>通过 Modbus RTU 读取离散输入（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtureadparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_rtu_holding_registers_cmd</code></td><td>通过 Modbus RTU 读取保持寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtureadparams</code></td></tr>
    <tr><td><code>/rm_driver/write_modbus_rtu_registers_cmd</code></td><td>通过 Modbus RTU 写入寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtuwriteparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_rtu_input_registers_cmd</code></td><td>通过 Modbus RTU 读取输入寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbusrtureadparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_tcp_coils_cmd</code></td><td>通过 Modbus TCP 读取线圈（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpreadparams</code></td></tr>
    <tr><td><code>/rm_driver/write_modbus_tcp_coils_cmd</code></td><td>通过 Modbus TCP 写入线圈（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpwriteparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_tcp_input_status_cmd</code></td><td>通过 Modbus TCP 读取离散输入（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpreadparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_tcp_holding_registers_cmd</code></td><td>通过 Modbus TCP 读取保持寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpreadparams</code></td></tr>
    <tr><td><code>/rm_driver/write_modbus_tcp_registers_cmd</code></td><td>通过 Modbus TCP 写入寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpwriteparams</code></td></tr>
    <tr><td><code>/rm_driver/read_modbus_tcp_input_registers_cmd</code></td><td>通过 Modbus TCP 读取输入寄存器（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Modbustcpreadparams</code></td></tr>
    <tr><td><code>/rm_driver/send_project_cmd</code></td><td>发送工程文件（控制器类型非 4）。</td><td><code>rm_ros_interfaces/msg/Sendproject</code></td></tr>
    <tr><td><code>/rm_driver/get_program_run_state_cmd</code></td><td>查询程序运行状态（控制器类型非 4）。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/start_force_position_move_cmd</code></td><td>启动力位混合透传。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/stop_force_position_move_cmd</code></td><td>停止力位混合透传。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/force_position_move_joint_cmd</code></td><td>发送关节力位混合透传指令。</td><td><code>rm_ros_interfaces/msg/Forcepositionmovejoint</code></td></tr>
    <tr><td><code>/rm_driver/force_position_move_pose_cmd</code></td><td>发送位姿力位混合透传指令。</td><td><code>rm_ros_interfaces/msg/Forcepositionmovepose</code></td></tr>
    <tr><td><code>/rm_driver/force_position_move_cmd</code></td><td>发送力位混合透传指令。</td><td><code>rm_ros_interfaces/msg/Forcepositionmove</code></td></tr>
    <tr><td><code>/rm_driver/set_force_postion_cmd</code></td><td>设置力位混合控制。</td><td><code>rm_ros_interfaces/msg/Setforceposition</code></td></tr>
    <tr><td><code>/rm_driver/stop_force_postion_cmd</code></td><td>停止力位混合控制。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/change_work_frame_cmd</code></td><td>切换工作坐标系。</td><td><code>std_msgs/msg/String</code></td></tr>
    <tr><td><code>/rm_driver/change_tool_frame_cmd</code></td><td>切换工具坐标系。</td><td><code>std_msgs/msg/String</code></td></tr>
    <tr><td><code>/rm_driver/get_curr_workFrame_cmd</code></td><td>查询当前工作坐标系。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_current_tool_frame_cmd</code></td><td>查询当前工具坐标系。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_all_tool_frame_cmd</code></td><td>查询全部工具坐标系。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_all_work_frame_cmd</code></td><td>查询全部工作坐标系。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_tool_voltage_cmd</code></td><td>设置末端供电电压。</td><td><code>std_msgs/msg/UInt16</code></td></tr>
    <tr><td><code>/rm_driver/set_joint_err_clear_cmd</code></td><td>清除指定关节错误。</td><td><code>rm_ros_interfaces/msg/Jointerrclear</code></td></tr>
    <tr><td><code>/rm_driver/set_gripper_pick_on_cmd</code></td><td>控制机械臂末端夹爪持续夹取。</td><td><code>rm_ros_interfaces/msg/Gripperpick</code></td></tr>
    <tr><td><code>/rm_driver/set_gripper_pick_cmd</code></td><td>控制机械臂末端夹爪夹取。</td><td><code>rm_ros_interfaces/msg/Gripperpick</code></td></tr>
    <tr><td><code>/rm_driver/set_gripper_position_cmd</code></td><td>设置机械臂末端夹爪位置。</td><td><code>rm_ros_interfaces/msg/Gripperset</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_posture_cmd</code></td><td>设置灵巧手姿态。</td><td><code>rm_ros_interfaces/msg/Handposture</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_seq_cmd</code></td><td>执行灵巧手动作序列。</td><td><code>rm_ros_interfaces/msg/Handseq</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_angle_cmd</code></td><td>设置灵巧手各自由度角度。</td><td><code>rm_ros_interfaces/msg/Handangle</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_speed_cmd</code></td><td>设置灵巧手速度。</td><td><code>rm_ros_interfaces/msg/Handspeed</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_force_cmd</code></td><td>设置灵巧手力度。</td><td><code>rm_ros_interfaces/msg/Handforce</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_follow_angle_cmd</code></td><td>设置灵巧手跟随角度。</td><td><code>rm_ros_interfaces/msg/Handangle</code></td></tr>
    <tr><td><code>/rm_driver/set_hand_follow_pos_cmd</code></td><td>设置灵巧手跟随位置。</td><td><code>rm_ros_interfaces/msg/Handangle</code></td></tr>
    <tr><td><code>/rm_driver/set_lift_speed_cmd</code></td><td>设置升降轴速度。</td><td><code>rm_ros_interfaces/msg/Liftspeed</code></td></tr>
    <tr><td><code>/rm_driver/set_lift_height_cmd</code></td><td>设置升降轴高度。</td><td><code>rm_ros_interfaces/msg/Liftheight</code></td></tr>
    <tr><td><code>/rm_driver/get_lift_state_cmd</code></td><td>查询升降轴状态。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/set_expand_speed_cmd</code></td><td>设置扩展轴速度。</td><td><code>std_msgs/msg/Int32</code></td></tr>
    <tr><td><code>/rm_driver/set_expand_pos_cmd</code></td><td>设置扩展轴目标位置。</td><td><code>rm_ros_interfaces/msg/Expandpos</code></td></tr>
    <tr><td><code>/rm_driver/get_expand_state_cmd</code></td><td>查询扩展轴状态。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_current_arm_state_cmd</code></td><td>查询当前机械臂状态。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/clear_force_data_cmd</code></td><td>将力传感器数据清零。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/get_force_data_cmd</code></td><td>查询力传感器数据。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><td><code>/rm_driver/clear_system_err_cmd</code></td><td>清除系统错误。</td><td><code>std_msgs/msg/Empty</code></td></tr>
    <tr><th colspan="3" align="center">夹爪话题</th></tr>
    <tr><td><code>/motion_control/gripper_target</code></td><td>设置 Dex1-1 目标开度，附带最新 gripper_feedback 的左右代次。</td><td><code>rm_ros_interfaces/msg/Dex1Opening</code></td></tr>
    <tr><td><code>/motion_control/gripper_command</code></td><td>旧版开度命令，默认关闭。启用 enable_legacy_command 后无法校验消息代次。</td><td><code>std_msgs/msg/Float32</code></td></tr>
  </tbody>
</table>

## 3 使用现场配置

若设备地址或串口与默认值不同，可直接编辑工作区源码中的两份 YAML，按第 2 节加载环境后使用以下命令。命令显式读取编辑后的文件，无需重新构建。

```bash
# 使用工作区中的配置同时启动两个驱动
ros2 launch \
  robot_control_bringup \
  rm75_dex1.launch.py \
  arm_config:=src/rm_driver/config/rm_75_config.yaml \
  gripper_config_file:=src/unitree_gripper/config/gripper.yaml
```
