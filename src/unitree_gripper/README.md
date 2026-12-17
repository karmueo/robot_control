# Unitree Dex1-1 夹爪 ROS 2 控制

该包在 Linux aarch64、ROS 2 Humble、Python 3.10 上运行。控制节点从 ROS 2 接收归一化开度，通过内置 Motor SDK C++ 扩展经本机串口直控 Dex1-1 电机，并从真实电机位置发布开度，无需独立厂商服务或夹爪专用 CycloneDDS。

## 首次准备与构建

在同时包含 `unitree_gripper` 和 `rm_ros_interfaces` 的工作区根目录运行以下命令，构建夹爪及其消息依赖。

```bash
./src/unitree_gripper/setup_gripper_env.sh
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m colcon build --packages-up-to unitree_gripper
```

准备脚本会使用系统 Python，验证 `g++`、`python3-dev`、`libserialport-dev` / `libserialport.so.0` 与随包提供的 `libUnitreeMotorSDK_Arm64.so` 及头文件，无需配置 `CYCLONEDDS_HOME` 或构建 CycloneDDS。访问串口通常需当前用户属于 `dialout` 组。

## 一键启动与串口配置

从工作区根目录执行；脚本内部会定位工作区，因此也可用脚本绝对路径从其他目录启动：

```bash
./src/unitree_gripper/run_gripper.sh
```

也可直接通过 ROS 2 launch 启动并指定配置文件：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch unitree_gripper gripper.launch.py config_file:=/path/to/gripper.yaml
```

节点默认自动扫描 `/dev/ttyUSB*`、`/dev/ttyCH343USB*`、`/dev/ttyACM*`，并按应答电机 ID 识别左侧（`1`）和右侧（`0`），支持单侧或双侧（共线或双端口）。当本机连接多个 USB 串口设备时，可在 `config/gripper.yaml`（或通过 `-c` / `config_file:=` 传入的 YAML）中设置 `serial_ports` 列表并优先填写 `/dev/serial/by-id/...` 等稳定设备别名。

旧版 `-n` 及 launch 参数 `network_interface` 仅保留用于兼容现有启动脚本，传入时会打印迁移提示并继续按串口配置启动，不再校验或依赖专用 DDS 网卡及 `CYCLONEDDS_HOME`。节点使用 ROS 2 常规中间件通信。

若单个夹爪的电机 ID 为 `1`，要让它使用右侧话题，请在本机 YAML 的 `dex1_gripper_node.ros__parameters` 下同时设置 `right_motor_id: 1` 和 `left_motor_id: 0`，重启后核对日志中的侧别、串口和 ID。两项必须一个为整数 `0`、另一个为整数 `1`，即使只连接一个电机也要保持映射唯一。参数只在启动时读取，不改写电机 ID。只有在线的侧别会建立专用话题，命令和反馈代次均按配置后的侧别处理。

同一台机器同一串口只允许一个直控节点访问。`rm75_dex1.launch.py` 已包含夹爪节点，不要再同时运行 `run_gripper.sh` 或另一个硬件 launch。若曾运行旧厂商服务端 `dex1_1_gripper_server`（含系统自启服务），需先停止该服务再启动；启动检查发现运行中的 `dex1_1_gripper_server` 会报错并列出 PID。

### 停用旧服务与回退步骤

- **迁移停用旧服务**：使用前确认 `pgrep -a dex1_1_gripper_server` 无残留进程；若配置过 systemd 自启服务，先执行停用（如 `sudo systemctl disable --now dex1_1_gripper_server` 或对应服务名），再运行本包启动入口。
- **回退旧版本**：先停止当前的 `dex1_gripper_node` 并确认其已退出、串口句柄已释放，再切回旧版安装目录与原 CycloneDDS 0.10.2 环境，使用原 `-n <网卡>` 或 `network_interface:=<网卡>` 参数启动旧入口。

| ROS 接口 | 消息类型 | 含义 |
| --- | --- | --- |
| `/motion_control/gripper_command` | `std_msgs/msg/Float32` | 旧版目标开度，默认关闭，`0.0` 全闭、`1.0` 全开 |
| `/motion_control/gripper_state` | `std_msgs/msg/Float32` | 来自在线电机的实际平均开度 |
| `/motion_control/gripper_target` | `rm_ros_interfaces/msg/Dex1Opening` | 带反馈代次的目标开度，适用于当前有反馈的在线侧 |
| `/motion_control/gripper_feedback` | `rm_ros_interfaces/msg/Dex1Opening` | 平均开度和各侧反馈代次 |
| `/motion_control/left_gripper_command` | `rm_ros_interfaces/msg/Dex1Opening` | 仅控制左侧电机（默认 ID `1`）的目标开度 |
| `/motion_control/left_gripper_state` | `rm_ros_interfaces/msg/Dex1Opening` | 左侧电机（默认 ID `1`）的实际开度和反馈代次 |
| `/motion_control/right_gripper_command` | `rm_ros_interfaces/msg/Dex1Opening` | 仅控制右侧电机（默认 ID `0`）的目标开度 |
| `/motion_control/right_gripper_state` | `rm_ros_interfaces/msg/Dex1Opening` | 右侧电机（默认 ID `0`）的实际开度和反馈代次 |

节点以 50 Hz 计算限速轨迹，串口工作线程以 2 ms 为目标周期与电机通信。每侧专用话题仅在探测到对应电机时建立。`Dex1Opening` 目标须带上对应反馈话题的两个反馈代次，`0` 表示该侧不参与。每侧收到合法目标且有新鲜反馈后，从实测位置开始运动。反馈异常、反馈超时或控制目标刷新超时时，该侧丢弃目标并更换代次。恢复后须用最新反馈代次重新发送目标。全部失联时停止发布开度。退出或收到 `SIGINT`/`SIGTERM` 时，节点对已进入位置控制的电机尝试制动后释放串口。

默认只接收带代次的目标。旧客户端可在 YAML 的 `ros__parameters` 下设置 `enable_legacy_command: true` 并重启节点。兼容订阅只保留最近一条消息，但 `Float32` 无法识别断线前发出、恢复后才送达的命令。需要拒绝此类命令时请保持默认设置。`gripper_state` 始终保留。

另开终端，加载 ROS 2 Humble 和当前工作区后可检查开度反馈、下发开度目标并在运行中调整双向共用速度（`max_speed_rad_s`，输出端角速度上限，单位 `rad/s`，默认 `6.0`，合法范围 `(0, 27.0]`）：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /motion_control/gripper_state
ros2 param get /dex1_gripper_node max_speed_rad_s
ros2 param set /dex1_gripper_node max_speed_rad_s 2.0
ros2 topic echo --once /motion_control/gripper_feedback
# 将下面两个变量替换为刚收到的左右代次，离线侧填 0
ros2 topic pub --once /motion_control/gripper_target rm_ros_interfaces/msg/Dex1Opening \
  "{opening: 0.5, left_feedback_epoch: ${LEFT_EPOCH}, right_feedback_epoch: ${RIGHT_EPOCH}}"
```

实机检查建议先设置低速（如 `2.0` rad/s），再依次发送 `0.5`、`0.0`、`1.0`，观察运动与状态反馈并在运动中切换速度验证双向调速及 `Ctrl+C` 退出制动。构建单元测试时可运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest src/unitree_gripper/test -q
```

包内 Motor SDK 头文件及 `libUnitreeMotorSDK_Arm64.so` 保留 BSD 3-Clause 许可证，来源与版权说明见 `UNITREE_SDK_LICENSE` 和 `THIRD_PARTY_NOTICES.md`。
