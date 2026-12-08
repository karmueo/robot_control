// 定义 USB 相机的 V4L2 采集配置。
#ifndef USB_CAMERA_CONFIGURATION_HPP_
#define USB_CAMERA_CONFIGURATION_HPP_

#include <cstdint>
#include <string>

namespace usb_camera
{

/** @brief 指定 V4L2 主视频节点及所需 MJPEG 采集模式。 */
struct CameraConfiguration
{
  std::string video_device;  ///< udev 生成的物理端口路径。
  int64_t width{1920};  ///< 图像宽度，单位为像素。
  int64_t height{1080};  ///< 图像高度，单位为像素。
  int64_t fps{30};  ///< 每秒采集帧数。
  double frame_timeout_seconds{5.0};  ///< 连续未收到有效帧的超时，单位为秒。
};

}  // namespace usb_camera

#endif  // USB_CAMERA_CONFIGURATION_HPP_
