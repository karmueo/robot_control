# USB 相机

本包在 Linux 上通过 V4L2 读取 USB 相机输出的 MJPEG，并在 `/usb_camera/image_raw/compressed` 发布 `sensor_msgs/msg/CompressedImage`。`format` 为 `jpeg`，`data` 为相机帧的原始字节。消息时间戳取自收到帧时的 ROS 时钟。

## 构建和启动

从工作区根目录执行以下命令。启动用户需有指定视频节点的读写权限。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select usb_camera
source install/setup.bash
ros2 launch usb_camera usb_camera.launch.py
```

[默认配置](config/usb_camera.yaml)绑定主机 `4.2` 物理端口，以 `1920×1080@30` 采集。更换端口时在 `video_device` 填入实际的 `/dev/v4l/by-path/*-video-index0` 路径。可用 `config:=src/usb_camera/config/usb_camera.yaml` 直接加载修改后的源码配置。也可通过同名启动参数逐项覆盖 `video_device`、`width`、`height`、`fps`、`frame_id` 和 `publish_reliability`。参数在节点启动时生效。

默认 `frame_id` 为 `usb_camera_optical_frame`，QoS 为 Reliable、Volatile、Keep Last 20。可设 `publish_reliability:=best_effort`。直接运行节点时可通过 `ros2 run usb_camera usb_camera_node --ros-args --params-file src/usb_camera/config/usb_camera.yaml` 加载同一配置。

## 验证

```bash
colcon test --packages-select usb_camera
colcon test-result --test-result-base build/usb_camera --verbose
ros2 topic info --verbose /usb_camera/image_raw/compressed
ros2 topic echo --once --field format /usb_camera/image_raw/compressed
ros2 topic hz /usb_camera/image_raw/compressed
```
