/**
 * @file capture_clock.hpp
 * @brief 校验 V4L2 单调采集时间，并映射到实机 ROS 系统时钟。
 */
#pragma once

#include <cstdint>
#include <limits>
#include <linux/videodev2.h>

#include "usb_camera/msg/timestamp_status.hpp"

namespace usb_camera
{
/** @brief 每台相机独立维护原始时间、映射时间和帧内取戳位置。 */
class CaptureClock
{
public:
  using Status = msg::TimestampStatus;  ///< 与图像以同一采集时刻关联。

  /**
   * @brief 用出队时测得的帧龄消除缓冲及调度延迟，失败不使用接收时间。
   * @param buffer 内核出队元数据，时间精度为微秒。
   * @param mono_ns 当前 CLOCK_MONOTONIC 纳秒时间。
   * @param ros_ns 同期 ROS 系统时间，单位纳秒，不支持仿真时传零。
   * @return 有效采集时间或带诊断的无效状态；异常帧不进入图像队列。
   */
  Status map(const v4l2_buffer & buffer, int64_t mono_ns, int64_t ros_ns)
  {
    Status result;  // 无效时保留零时间戳。
    const auto reject = [&](const char * reason) {  // 不抛异常，保持采集线程运行。
        result.reason = reason;
        return result;
      };
    if ((buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
      return reject("V4L2 未提供单调时钟时间戳");
    }
    switch (buffer.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) {
      case V4L2_BUF_FLAG_TSTAMP_SRC_EOF: result.source = Status::SOURCE_EOF; break;
      case V4L2_BUF_FLAG_TSTAMP_SRC_SOE: result.source = Status::SOURCE_SOE; break;
      default: return reject("V4L2 取戳来源未知");
    }
    constexpr int64_t second = 1'000'000'000;  // 每秒纳秒数。
    const auto & time = buffer.timestamp;  // 内核 timeval，先限制范围再做乘法。
    if (mono_ns <= 0 || ros_ns <= 0 || time.tv_sec < 0 || time.tv_sec > mono_ns / second ||
      time.tv_sec >= std::numeric_limits<int64_t>::max() / second ||
      time.tv_usec < 0 || time.tv_usec >= 1'000'000)
    {
      return reject("采集时钟或时间戳无效");
    }
    const int64_t capture = time.tv_sec * second + time.tv_usec * 1000;  // 单调采集时刻。
    if (capture <= 0 || capture > mono_ns) {
      return reject("V4L2 采集时间为零或超前");
    }
    const int64_t mapped = ros_ns - (mono_ns - capture);  // 映射后的 ROS 采集时间。
    if (mapped <= 0 || mapped / second > std::numeric_limits<int32_t>::max()) {
      return reject("映射时间超出 ROS 时间范围");
    }
    if (source_ != Status::SOURCE_UNKNOWN && source_ != result.source) {
      source_ = result.source;
      return reject("V4L2 取戳来源发生变化");
    }
    if (capture <= last_capture_ || mapped <= last_mapped_) {
      return reject("相机采集时间未递增");
    }
    source_ = result.source;
    last_capture_ = capture;
    last_mapped_ = mapped;
    result.stamp.sec = static_cast<int32_t>(mapped / second);
    result.stamp.nanosec = static_cast<uint32_t>(mapped % second);
    result.valid = true;
    return result;
  }

private:
  uint8_t source_{Status::SOURCE_UNKNOWN};  ///< 最近确认的取戳位置。
  int64_t last_capture_{0};  ///< 上一张有效图像的单调采集时间，单位 ns。
  int64_t last_mapped_{0};  ///< 上一张有效图像的 ROS 采集时间，单位 ns。
};
}  // namespace usb_camera
