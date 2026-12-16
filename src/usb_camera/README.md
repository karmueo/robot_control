# USB 相机

本包在 Linux 和 ROS 2 Humble 下通过 V4L2 采集 USB 相机的 MJPEG，并发布相机原生 JPEG。以下命令均从工作区根目录执行。启动用户需有目标视频节点的读写权限。[包依赖](package.xml)

## 1.1 构建

```bash
# 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash
```

表 1 环境加载参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 脚本路径 | 加载当前终端的 ROS 2 环境 | 输入文件 | 必填。构建前使用 Humble 的 `/opt/ros/humble/setup.bash`，构建后使用工作区的 `install/setup.bash`。 |

```bash
# 构建 USB 相机包
colcon build \
  --packages-select usb_camera
```

表 2 构建参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--packages-select` | 按名称选择要构建的包 | 输入包名 | 本例为 `usb_camera`。支持一个或多个包名，省略时按工作区默认范围构建。 |

## 1.2 配置相机

随包配置绑定主机的 `4.2` 物理端口。更换设备或模式时，在 `/**` 下的 `ros__parameters` 修改对应值。宽、高和帧率必须组成相机支持的 MJPEG 模式，修改后需重启节点。[默认 YAML](config/usb_camera.yaml) · [节点参数](src/usb_camera_node.cpp) · [模式协商](src/v4l2_camera.cpp)

表 3 `usb_camera.yaml` 配置参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `video_device` | 指定相机的主视频节点 | 输入设备路径 | 随包值为 `/dev/v4l/by-path/platform-3610000.usb-usb-0:4.2:1.0-video-index0`。须提供实际存在的 `/dev/v4l/by-path/*-video-index0` 路径。 |
| `width` | 设置图像宽度，单位为像素 | 输入整数 | `1920`。使用相机支持的正整数。 |
| `height` | 设置图像高度，单位为像素 | 输入整数 | `1080`。使用相机支持的正整数。 |
| `fps` | 设置采集帧率，单位为帧每秒 | 输入整数 | `30`。使用相机支持的正整数。 |
| `frame_id` | 设置消息头中的相机光学坐标系 | 输入字符串 | `usb_camera_optical_frame`。使用非空字符串。 |
| `publish_reliability` | 选择话题的 QoS 可靠性 | 行为控制项 | `reliable`。也可设为 `best_effort`。 |

## 1.3 启动相机

```bash
# 加载已构建的工作区环境
source \
  install/setup.bash
```

环境脚本参数见表 1。

```bash
# 使用随包配置启动相机
ros2 launch \
  usb_camera \
  usb_camera.launch.py
```

要直接使用修改后的源码配置，在启动命令末尾加 `config:=src/usb_camera/config/usb_camera.yaml`。非空的同名启动参数优先于所加载的 YAML。参数取值见表 3。[启动文件](launch/usb_camera.launch.py)

表 4 `ros2 launch` 相机启动参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 包名 | 定位 ROS 2 包 | 输入包名 | 本例为 `usb_camera`。 |
| 启动文件名 | 选择相机启动入口 | 输入文件名 | 本例为 `usb_camera.launch.py`。 |
| `config:=<路径>` | 选择相机参数文件 | 输入 YAML 文件 | 默认使用 `usb_camera` 已安装的 `config/usb_camera.yaml`。须为存在的文件。 |
| `video_device:=<路径>` | 覆盖相机设备路径 | 输入设备路径 | 默认取 YAML 值。使用表 3 的主视频节点路径。 |
| `width:=<像素>` | 覆盖图像宽度 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数。 |
| `height:=<像素>` | 覆盖图像高度 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数。 |
| `fps:=<帧率>` | 覆盖采集帧率 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数。 |
| `frame_id:=<坐标系>` | 覆盖消息头中的光学坐标系 | 输入字符串 | 默认取 YAML 值。使用非空字符串。 |
| `publish_reliability:=<策略>` | 覆盖话题的 QoS 可靠性 | 行为控制项 | 默认取 YAML 值。支持 `reliable` 和 `best_effort`。 |

## 1.4 发布的话题

表 5 相机发布的话题

| ROS 2 话题 | 消息类型 | 发布内容 |
| --- | --- | --- |
| `/usb_camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | `format` 为 `jpeg`，`data` 为相机帧的原始 JPEG 字节。`header.stamp` 取 V4L2 采集时刻映射后的 ROS 时间，`header.frame_id` 取自 `frame_id`。 |
| `/usb_camera/timestamp_status` | `usb_camera/msg/TimestampStatus` | 可靠发布每次取帧的时间状态，包含 `stamp`、`source`、`valid` 和 `reason`。 |

两路话题均相对于节点命名空间。实机采集使用同一主机的 CLOCK_MONOTONIC，按出队时的 ROS 系统时间减去帧龄得到采集时间。仅支持单调时间戳和已知取戳位置（EOF 帧结束或 SOE 曝光开始），请关闭仿真时钟。有效状态与图像按相同的采集时间关联。发布队列覆盖旧图像时可能只收到状态。时间无效、倒退或来源切换时只发无效状态，时间为零，驱动继续采集。硬件断开和无帧超时仍按原有机制处理。

随包配置以 `1920×1080@30` 采集。发布端 QoS 默认为 Reliable，持久性为 Volatile，历史策略为 Keep Last，深度为 20。[默认 YAML](config/usb_camera.yaml) · [发布实现](src/usb_camera_node.cpp)

## 1.5 直接运行节点

在已加载 `install/setup.bash` 的终端中运行。配置文件使用表 3 所列参数。[节点入口](CMakeLists.txt)

```bash
# 直接运行节点并加载源码目录中的 YAML
ros2 run \
  usb_camera \
  usb_camera_node \
  --ros-args \
  --params-file src/usb_camera/config/usb_camera.yaml
```

表 6 `ros2 run` 直接启动参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 包名 | 定位 ROS 2 包 | 输入包名 | 本例为 `usb_camera`。 |
| 可执行名 | 选择相机节点 | 输入可执行名 | 本例为 `usb_camera_node`。 |
| `--ros-args` | 标记后续为传给节点的 ROS 参数 | 行为控制项 | 使用 `--params-file` 时需要。 |
| `--params-file` | 向节点加载参数文件 | 输入 YAML 文件 | 本例用 `src/usb_camera/config/usb_camera.yaml`。直接启动时须提供有效的 `video_device`。 |

## 1.6 验证

### 1.6.1 检查运行中的相机

在相机节点运行时，另开终端并进入工作区根目录。

```bash
# 加载工作区环境
source \
  install/setup.bash
```

```bash
# 检查发布话题的类型和 QoS
ros2 topic info \
  --verbose \
  /usb_camera/image_raw/compressed
```

表 7 `ros2 topic info` 参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 话题名 | 指定要检查的话题 | 输入话题名 | 本例使用表 5 的话题。 |
| `--verbose`、`-v` | 显示节点和 QoS 等详细信息 | 行为控制项 | 省略时显示话题类型及端点数量。 |

```bash
# 读取一帧的格式字段，应得到 jpeg
ros2 topic echo \
  --once \
  --field format \
  /usb_camera/image_raw/compressed
```

表 8 `ros2 topic echo` 参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--once` | 收到第一条消息后退出 | 行为控制项 | 省略时持续输出收到的消息。 |
| `--field` | 只输出指定字段 | 输入字段名 | 本例为 `format`。省略时输出整条消息。 |
| 话题名 | 指定要订阅的话题 | 输入话题名 | 本例使用表 5 的话题。 |

```bash
# 测量订阅端收到图像的帧率，按 Ctrl+C 结束
ros2 topic hz \
  /usb_camera/image_raw/compressed
```

表 9 `ros2 topic hz` 参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 话题名 | 指定要测量接收频率的话题 | 输入话题名 | 本例使用表 5 的话题。 |

### 1.6.2 运行离线测试

在已构建相机包并加载 ROS 2 环境的终端中执行。测试用例覆盖 V4L2 采集和最新帧缓冲。[测试定义](CMakeLists.txt)

```bash
# 运行 USB 相机包的离线测试
colcon test \
  --packages-select usb_camera
```

表 10 `colcon test` 参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--packages-select` | 按名称选择要测试的包 | 输入包名 | 本例为 `usb_camera`。支持一个或多个包名，省略时按工作区默认范围测试。 |

```bash
# 查看相机包的测试结果及失败详情
colcon test-result \
  --test-result-base build/usb_camera \
  --verbose
```

表 11 `colcon test-result` 参数

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--test-result-base` | 搜索指定目录下的测试结果 | 输入目录 | 默认 `build`。本例限定为 `build/usb_camera`。 |
| `--verbose` | 显示错误和失败的详细信息 | 行为控制项 | 省略时仅给出结果摘要。 |
