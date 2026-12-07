# ROS 2 机械臂和夹爪控制

在 Ubuntu 22.04、ROS 2 Humble 工作区根目录运行。Dex1-1 随包 SDK 支持 Linux AArch64。x86-64 可用 `colcon build --packages-up-to rm_driver` 单独构建机械臂及其接口。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
src/unitree_gripper/setup_gripper_env.sh
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_control_bringup rm75_dex1.launch.py
```

启动前核对控制器 IP、UDP 反馈主机地址和夹爪串口。可传入 `arm_config:=/path/to/arm.yaml` 和 `gripper_config_file:=/path/to/gripper.yaml`。组合中的任一节点退出时结束整组启动。单独使用设备可运行 `ros2 launch rm_driver rm_75_driver.launch.py` 或 `ros2 launch unitree_gripper gripper.launch.py`。

其他工作区先加载本工作区的 `install/setup.bash` 再构建。机械臂消息及服务见 [rm_ros_interfaces](src/rm_ros_interfaces)，夹爪话题与参数见[夹爪说明](src/unitree_gripper/README.md)。

驱动与消息源自 karmueo/ros2_rm_robot 的 17b4ba0a3516a3ace33b2889532358f43e698d78，夹爪桥源自 FastUMI_Data 的 3be406be7629f24cc1d62f480e4eee048cf69330。随包 SDK 保留各自版权声明。[Unitree 第三方说明](src/unitree_gripper/THIRD_PARTY_NOTICES.md)
