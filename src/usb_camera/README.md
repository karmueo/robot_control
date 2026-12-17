# USB 相机

## 目录

- [1 构建、配置与启动](#sec-1)
  - [1.1 构建](#sec-1-1)
  - [1.2 配置相机](#sec-1-2)
    - [1.2.1 查找视频节点](#sec-1-2-1)
    - [1.2.2 预览画面](#sec-1-2-2)
    - [1.2.3 填写设备路径](#sec-1-2-3)
  - [1.3 启动相机](#sec-1-3)
- [2 发布的话题](#sec-2)
- [3 直接运行节点（可选）](#sec-3)
- [4 验证](#sec-4)
  - [4.1 检查运行中的相机](#sec-4-1)
  - [4.2 运行离线测试](#sec-4-2)
- [附录](#appendix)
  - [表格名录](#table-index)

本包在 Linux 和 ROS 2 Humble 下通过 V4L2 采集 USB 相机的 MJPEG，并发布相机原生 JPEG。以下命令均从工作区根目录执行。请先安装 [包依赖](package.xml) 和 colcon，确保当前用户可读写目标视频节点。预览画面还需要 ffplay 和图形桌面。

<a id="sec-1"></a>

## 1 构建、配置与启动

<a id="sec-1-1"></a>

### 1.1 构建

```bash
# 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash
```

<a id="table-1"></a>

表 1 环境加载参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 脚本路径 | 加载当前终端的 ROS 2 环境 | 输入文件 | 必填。构建前使用 Humble 的 `/opt/ros/humble/setup.bash`，构建后使用工作区的 `install/setup.bash`。 |

```bash
# 构建 USB 相机包
colcon build \
  --packages-select usb_camera
```

<a id="table-2"></a>

表 2 构建参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `--packages-select` | 按名称选择要构建的包 | 输入包名 | 本例为 `usb_camera`。支持一个或多个包名，省略时按工作区默认范围构建。 |

<a id="sec-1-2"></a>

### 1.2 配置相机

<a id="sec-1-2-1"></a>

#### 1.2.1 查找视频节点

```bash
# 列出视频节点以及按物理端口和设备 ID 建立的符号链接
ls \
  -l \
  /dev/video* \
  /dev/v4l/by-path/* \
  /dev/v4l/by-id/*
```

优先查看 `by-path` 下以 `-video-index0` 结尾的链接。以下示例省略了权限等字段，箭头右侧的 `../../video0` 对应 `/dev/video0`。

```text
/dev/v4l/by-path/platform-3610000.usb-usb-0:4.2:1.0-video-index0 -> ../../video0
```

<a id="table-3"></a>

表 3 `ls` 设备查询参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `-l` | 显示权限和符号链接目标 | 行为控制项 | 省略时默认只列名称。 |
| 路径 | 指定要查看的节点和链接 | 输入路径 | 可提供多个路径，省略时列出当前目录。Shell 将 `*` 展开为匹配的文件名。 |

<a id="sec-1-2-2"></a>

#### 1.2.2 预览画面

先停止占用相机的节点。每次只传一个具体的设备路径，避免 Shell 将 `/dev/video*` 展开为多个输入。

```bash
# 预览示例节点的 MJPEG 画面
ffplay \
  -f v4l2 \
  -input_format mjpeg \
  /dev/video0
```

用手遮挡目标相机的镜头，观察画面是否随之变暗。按 `q` 退出并释放设备。若画面不符，将 `/dev/video0` 换成其他候选节点（如 `/dev/video2`）逐个预览。

<a id="table-4"></a>

表 4 `ffplay` 预览参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `-f` | 指定输入设备接口 | 输入格式 | 默认自动探测，本例用 `v4l2`。 |
| `-input_format` | 指定相机输出格式 | 输入格式 | 默认由 V4L2 协商，本节点要求相机支持 `mjpeg`。 |
| 设备路径 | 选择预览节点 | 输入设备路径 | 必填，使用上一步查到的单个 `/dev/videoN`，其中 `N` 为实际编号。 |

<a id="sec-1-2-3"></a>

#### 1.2.3 填写设备路径

在 `ls -l` 输出中找到指向已确认节点的 `by-path` 链接，将**箭头左侧以 `-video-index0` 结尾的完整路径**填入 [usb_camera.yaml](config/usb_camera.yaml) 的 `/**` → `ros__parameters` → `video_device`。[节点校验](src/usb_camera_node.cpp)不接受 `/dev/videoN` 或 `by-id` 路径。

随包路径对应示例主机的 `4.2` 端口。更换 USB 端口后需重新核对路径。宽、高和帧率必须组成[相机支持的 MJPEG 模式](src/v4l2_camera.cpp)。修改配置后重启节点。

<a id="table-5"></a>

表 5 `usb_camera.yaml` 配置参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `video_device` | 指定相机的主视频节点 | 输入设备路径 | 节点默认空，必填。使用实际存在的 `/dev/v4l/by-path/*-video-index0` 路径。 |
| `width` | 设置图像宽度，单位为像素 | 输入整数 | `1920`。使用相机支持的正整数（最大 4294967295）。 |
| `height` | 设置图像高度，单位为像素 | 输入整数 | `1080`。使用相机支持的正整数（最大 4294967295）。 |
| `fps` | 设置采集帧率，单位为帧每秒 | 输入整数 | `30`。使用相机支持的正整数（最大 4294967295）。 |
| `frame_id` | 设置消息头中的相机光学坐标系 | 输入字符串 | `usb_camera_optical_frame`。使用非空字符串。 |
| `publish_reliability` | 选择话题的 QoS 可靠性 | 行为控制项 | `reliable`。也可设为 `best_effort`。 |

<a id="sec-1-3"></a>

### 1.3 启动相机

[启动文件](launch/usb_camera.launch.py) 每次启动一台相机。请关闭仿真时钟。组合启动多台相机时，在 [robot_control_bringup 的清单](../robot_control_bringup/config/usb_cameras.yaml) 中配置各实例，详见[组合启动说明](../robot_control_bringup/README.md)。单独调试时可传入 `namespace:=/usb_camera/wrist frame_id:=wrist_camera_optical_frame`，使话题和坐标系与默认组合启动一致。下文话题示例使用独立启动的默认命名空间。

```bash
# 加载已构建的工作区环境
source \
  install/setup.bash
```

以下命令直接读取刚编辑的源码配置。省略 `config` 时使用已安装的配置。非空的同名启动参数优先于 YAML。

```bash
# 使用源码配置启动相机
ros2 launch \
  usb_camera \
  usb_camera.launch.py \
  config:=src/usb_camera/config/usb_camera.yaml
```

<a id="table-6"></a>

表 6 `ros2 launch` 相机启动参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 包名 | 定位 ROS 2 包 | 输入包名 | 本例为 `usb_camera`。 |
| 启动文件名 | 选择相机启动入口 | 输入文件名 | 本例为 `usb_camera.launch.py`。 |
| `namespace:=<命名空间>` | 设置节点及两个发布话题的命名空间 | 输入字符串 | 默认 `/usb_camera`。 |
| `config:=<路径>` | 选择相机参数文件 | 输入 YAML 文件 | 默认使用 `usb_camera` 已安装的 `config/usb_camera.yaml`。须为存在的文件。 |
| `video_device:=<路径>` | 覆盖相机设备路径 | 输入设备路径 | 默认取 YAML 值。使用表 5 的主视频节点路径。 |
| `width:=<像素>` | 覆盖图像宽度 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数（最大 4294967295）。 |
| `height:=<像素>` | 覆盖图像高度 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数（最大 4294967295）。 |
| `fps:=<帧率>` | 覆盖采集帧率 | 输入整数 | 默认取 YAML 值。使用相机支持的正整数（最大 4294967295）。 |
| `frame_id:=<坐标系>` | 覆盖消息头中的光学坐标系 | 输入字符串 | 默认取 YAML 值。使用非空字符串。 |
| `publish_reliability:=<策略>` | 覆盖话题的 QoS 可靠性 | 行为控制项 | 默认取 YAML 值。支持 `reliable` 和 `best_effort`。 |

<a id="sec-2"></a>

## 2 发布的话题

<a id="table-7"></a>

表 7 相机发布的话题

| **ROS 2 话题** | **消息类型** | **发布内容** |
| --- | --- | --- |
| `/usb_camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | `format` 为 `jpeg`，`data` 为相机帧的原始 JPEG 字节。`header.stamp` 取 V4L2 采集时刻映射后的 ROS 时间，`header.frame_id` 取自 `frame_id`。 |
| `/usb_camera/timestamp_status` | `usb_camera/msg/TimestampStatus` | 可靠发布每次取帧的时间状态，包含 `stamp`、`source`、`valid` 和 `reason`。 |

两路话题均相对于节点命名空间。实机采集使用同一主机的 CLOCK_MONOTONIC，按出队时的 ROS 系统时间减去帧龄得到采集时间。仅支持单调时间戳和已知取戳位置（EOF 帧结束或 SOE 曝光开始）。

有效状态与图像按相同的采集时间关联。发布队列覆盖旧图像时可能只收到状态。时间无效、倒退或来源切换时只发无效状态，时间为零，驱动继续采集。

随包配置以 `1920×1080@30` 采集。发布端 QoS 默认为 Reliable，持久性为 Volatile，历史策略为 Keep Last，深度为 20。[默认 YAML](config/usb_camera.yaml) · [发布实现](src/usb_camera_node.cpp)

<a id="sec-3"></a>

## 3 直接运行节点（可选）

如需跳过启动文件，请先停止占用相机的节点，关闭仿真时钟，并在已加载 `install/setup.bash` 的终端中运行。配置文件使用表 5 所列参数。[节点入口](CMakeLists.txt)

```bash
# 直接运行节点并加载源码目录中的 YAML
ros2 run \
  usb_camera \
  usb_camera_node \
  --ros-args \
  --params-file src/usb_camera/config/usb_camera.yaml
```

<a id="table-8"></a>

表 8 `ros2 run` 直接启动参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 包名 | 定位 ROS 2 包 | 输入包名 | 本例为 `usb_camera`。 |
| 可执行名 | 选择相机节点 | 输入可执行名 | 本例为 `usb_camera_node`。 |
| `--ros-args` | 标记后续为传给节点的 ROS 参数 | 行为控制项 | 使用 `--params-file` 时需要。 |
| `--params-file` | 向节点加载参数文件 | 输入 YAML 文件 | 本例用 `src/usb_camera/config/usb_camera.yaml`。直接启动时须提供有效的 `video_device`。 |

<a id="sec-4"></a>

## 4 验证

<a id="sec-4-1"></a>

### 4.1 检查运行中的相机

在相机节点运行时，另开终端并进入工作区根目录。若修改了命名空间，请同步替换以下话题前缀。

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

<a id="table-9"></a>

表 9 `ros2 topic info` 参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 话题名 | 指定要检查的话题 | 输入话题名 | 本例使用表 7 的话题。 |
| `--verbose`、`-v` | 显示节点和 QoS 等详细信息 | 行为控制项 | 省略时显示话题类型及端点数量。 |

```bash
# 读取一帧的格式字段，应得到 jpeg
ros2 topic echo \
  --once \
  --field format \
  /usb_camera/image_raw/compressed
```

<a id="table-10"></a>

表 10 `ros2 topic echo` 参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `--once` | 收到第一条消息后退出 | 行为控制项 | 省略时持续输出收到的消息。 |
| `--field` | 只输出指定字段 | 输入字段名 | 本例为 `format`。省略时输出整条消息。 |
| 话题名 | 指定要订阅的话题 | 输入话题名 | 本例使用表 7 的话题。 |
| 消息类型 | 指定订阅类型 | 输入值 | 默认从话题推断。 |
| `--qos-profile` | 选择 QoS 预设 | 输入值 | 默认自动选择，可用 sensor_data。 |
| `--qos-depth` | 设置队列深度 | 输入值 | 默认沿用配置，输入整数。 |
| `--qos-history` | 设置历史策略 | 输入值 | 默认沿用配置，可用 keep_last 或 keep_all。 |
| `--qos-reliability` | 设置可靠性 | 输入值 | 默认自动匹配，可用 reliable 或 best_effort。 |
| `--qos-durability` | 设置持久性 | 输入值 | 默认自动匹配，可用 volatile 或 transient_local。 |
| `--csv` | 输出 CSV | 行为控制项 | 默认输出 YAML。 |
| `--full-length`、`-f` | 完整显示长字段 | 行为控制项 | 默认截断。 |
| `--truncate-length`、`-l` | 设置截断长度 | 输入值 | 默认 128，输入非负整数。 |
| `--no-arr` | 隐藏数组 | 行为控制项 | 默认显示。 |
| `--no-str` | 隐藏字符串 | 行为控制项 | 默认显示。 |
| `--flow-style` | 使用行内 YAML | 行为控制项 | 默认使用块格式。 |
| `--no-lost-messages` | 隐藏丢帧报告 | 行为控制项 | 默认报告。 |
| `--lost-messages` | 兼容旧版本 | 行为控制项 | 已弃用，无效果。 |
| `--raw` | 显示序列化数据 | 行为控制项 | 默认反序列化。 |
| `--filter` | 筛选消息 | 输入值 | 默认不过滤，输入 Python 表达式。 |

```bash
# 测量订阅端收到图像的帧率，按 Ctrl+C 结束
ros2 topic hz \
  /usb_camera/image_raw/compressed
```

<a id="table-11"></a>

表 11 `ros2 topic hz` 参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| 话题名 | 指定要测量接收频率的话题 | 输入话题名 | 本例使用表 7 的话题。 |
| `--window`、`-w` | 设置统计窗口的消息数 | 输入整数 | 默认 10000，须为正整数。 |
| `--filter` | 筛选参与统计的消息 | 输入 Python 表达式 | 默认不过滤。 |
| `--wall-time` | 使用系统时间 | 行为控制项 | 默认使用 ROS 时间。 |

<a id="sec-4-2"></a>

### 4.2 运行离线测试

在已构建相机包并加载 ROS 2 环境的终端中执行。测试用例覆盖 V4L2 采集和最新帧缓冲。[测试定义](CMakeLists.txt)

```bash
# 运行 USB 相机包的离线测试
colcon test \
  --packages-select usb_camera
```

<a id="table-12"></a>

表 12 `colcon test` 参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `--packages-select` | 按名称选择要测试的包 | 输入包名 | 本例为 `usb_camera`。支持一个或多个包名，省略时按工作区默认范围测试。 |

```bash
# 查看相机包的测试结果及失败详情
colcon test-result \
  --test-result-base build/usb_camera \
  --verbose
```

<a id="table-13"></a>

表 13 `colcon test-result` 参数

| **支持的参数／配置项** | **参数作用** | **输入/输出** | **默认值/支持的值** |
| --- | --- | --- | --- |
| `--test-result-base` | 搜索指定目录下的测试结果 | 输入目录 | 默认 `build`。本例限定为 `build/usb_camera`。 |
| `--verbose` | 显示错误和失败的详细信息 | 行为控制项 | 省略时仅给出结果摘要。 |

<a id="appendix"></a>

## 附录

<a id="table-index"></a>

### 表格名录

- [表 1 环境加载参数](#table-1)
- [表 2 构建参数](#table-2)
- [表 3 `ls` 设备查询参数](#table-3)
- [表 4 `ffplay` 预览参数](#table-4)
- [表 5 `usb_camera.yaml` 配置参数](#table-5)
- [表 6 `ros2 launch` 相机启动参数](#table-6)
- [表 7 相机发布的话题](#table-7)
- [表 8 `ros2 run` 直接启动参数](#table-8)
- [表 9 `ros2 topic info` 参数](#table-9)
- [表 10 `ros2 topic echo` 参数](#table-10)
- [表 11 `ros2 topic hz` 参数](#table-11)
- [表 12 `colcon test` 参数](#table-12)
- [表 13 `colcon test-result` 参数](#table-13)
