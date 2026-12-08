// 将 V4L2 采集的原生 JPEG 帧发布到 ROS 2。
#include <atomic>
#include <chrono>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include "usb_camera/latest_frame_buffer.hpp"
#include "usb_camera/v4l2_camera.hpp"

namespace usb_camera
{

/** @brief 持有相机和独立发布线程，采集速度不受 ROS 发布耗时限制。 */
class UsbCameraNode : public rclcpp::Node
{
public:
  /** @brief 读取启动参数、协商采集模式并启动 JPEG 发布。 */
  UsbCameraNode()
  : Node("usb_camera_node", "/usb_camera")
  {
    rcl_interfaces::msg::ParameterDescriptor startup_parameter;
    startup_parameter.read_only = true;
    CameraConfiguration config;
    config.video_device = declare_parameter("video_device", config.video_device, startup_parameter);
    config.width = declare_parameter("width", config.width, startup_parameter);
    config.height = declare_parameter("height", config.height, startup_parameter);
    config.fps = declare_parameter("fps", config.fps, startup_parameter);
    frame_id_ = declare_parameter<std::string>(
      "frame_id", "usb_camera_optical_frame", startup_parameter);
    const auto reliability = declare_parameter<std::string>(
      "publish_reliability", "reliable", startup_parameter);

    const std::filesystem::path device_path(config.video_device);
    const auto filename = device_path.filename().string();
    constexpr std::string_view main_video_suffix = "-video-index0";
    if (device_path.parent_path() != "/dev/v4l/by-path" ||
      filename.size() <= main_video_suffix.size() ||
      filename.compare(filename.size() - main_video_suffix.size(),
      main_video_suffix.size(), main_video_suffix) != 0)
    {
      throw std::invalid_argument("video_device must use /dev/v4l/by-path/*-video-index0");
    }
    for (const auto value : {config.width, config.height, config.fps}) {
      if (value <= 0 || value > std::numeric_limits<uint32_t>::max()) {
        throw std::invalid_argument("width, height and fps must be positive V4L2 values");
      }
    }
    if (frame_id_.empty()) {
      throw std::invalid_argument("frame_id must not be empty");
    }

    auto qos = rclcpp::QoS(20).reliable().durability_volatile();
    if (reliability == "best_effort") {
      qos.best_effort();
    } else if (reliability != "reliable") {
      throw std::invalid_argument("publish_reliability must be reliable or best_effort");
    }
    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>("image_raw/compressed", qos);
    camera_ = std::make_unique<V4l2Camera>(
      config, &UsbCameraNode::receive_frame, this,
      [this](const std::string & message) {RCLCPP_WARN(get_logger(), "%s", message.c_str());});
    RCLCPP_INFO(
      get_logger(), "MJPEG %s: %ldx%ld @ %ld FPS -> %s", config.video_device.c_str(),
      static_cast<long>(config.width), static_cast<long>(config.height),
      static_cast<long>(config.fps), publisher_->get_topic_name());
    publish_thread_ = std::thread(&UsbCameraNode::publish_frames, this);
  }

  ~UsbCameraNode() override
  {
    // 先等采集回调结束，再关闭缓存并唤醒发布线程。
    camera_.reset();
    frames_.close();
    if (publish_thread_.joinable()) {
      publish_thread_.join();
    }
  }

  /** @brief 检查采集或发布是否失败，并记录驱动错误。 */
  bool failed() const
  {
    if (camera_->failed()) {
      RCLCPP_ERROR(get_logger(), "%s", camera_->error_message().c_str());
      return true;
    }
    return publish_failed_.load();
  }

private:
  /** @brief 在驱动缓冲区重新入队前复制有效字节，并用 ROS 时钟打戳。 */
  static void receive_frame(const uint8_t * data, size_t size, void * context)
  {
    auto & node = *static_cast<UsbCameraNode *>(context);
    sensor_msgs::msg::CompressedImage message;
    message.header.stamp = node.now();
    message.header.frame_id = node.frame_id_;
    message.format = "jpeg";
    message.data.assign(data, data + size);
    node.frames_.push(std::move(message));
  }

  /** @brief 发布最新待处理帧，保持驱动读帧和重新入队独立。 */
  void publish_frames()
  {
    const auto context = get_node_base_interface()->get_context();
    try {
      while (auto message = frames_.wait_and_take()) {
        if (!rclcpp::ok(context)) {
          return;
        }
        publisher_->publish(*message);
      }
    } catch (const std::exception & error) {
      if (rclcpp::ok(context)) {
        RCLCPP_ERROR(get_logger(), "JPEG publish failed: %s", error.what());
        publish_failed_ = true;
      }
    }
  }

  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
  LatestFrameBuffer<sensor_msgs::msg::CompressedImage> frames_;
  std::atomic<bool> publish_failed_{false};
  std::unique_ptr<V4l2Camera> camera_;
  std::thread publish_thread_;
};

}  // namespace usb_camera

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<usb_camera::UsbCameraNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok()) {
      if (node->failed()) {
        exit_code = 1;
        break;
      }
      executor.spin_once(std::chrono::milliseconds(100));
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("usb_camera_node"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
