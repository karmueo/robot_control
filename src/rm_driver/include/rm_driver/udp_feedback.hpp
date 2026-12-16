// Copyright (c) 2024 Shanghai Artificial Intelligence Laboratory
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef RM_DRIVER__UDP_FEEDBACK_HPP_
#define RM_DRIVER__UDP_FEEDBACK_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <iterator>
#include <mutex>
#include <string>
#include <utility>

#include "rm_driver/rm_define.h"
#include "rm_ros_interfaces/msg/rmplusbase.hpp"
#include "rm_ros_interfaces/msg/rmplusstate.hpp"

namespace rm_driver
{

template<size_t N>
std::string sdk_string(const char (& source)[N])
{
  return std::string(source, std::find(source, source + N, '\0'));
}

struct UdpSample
{
  rm_realtime_arm_joint_state_t frame;
  int64_t stamp_ns;
};

// SDK 回调写入最近一帧，ROS 定时器取走副本后可在锁外发布整帧。
class UdpFeedback
{
public:
  void activate(const std::string & arm_ip, std::function<int64_t()> now)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    arm_ip_ = arm_ip;
    now_ = std::move(now);
    pending_ = false;
    ++generation_;
  }

  void deactivate()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    now_ = nullptr;
    pending_ = false;
  }

  void push(const rm_realtime_arm_joint_state_t & frame)
  {
    // 跨越重连才取得锁的 SDK 回调仍属于进入函数时的连接。
    const auto generation = generation_.load();
    if (frame.errCode != 0 ||
      frame.err.err_len > sizeof(frame.err.err) / sizeof(frame.err.err[0]))
    {
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    if (generation != generation_.load() || !now_ || arm_ip_ != sdk_string(frame.arm_ip)) {
      return;
    }
    sample_ = {frame, now_()};
    pending_ = true;
  }

  bool take(UdpSample & sample)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!pending_) {
      return false;
    }
    sample = sample_;
    pending_ = false;
    return true;
  }

private:
  std::atomic<uint64_t> generation_{0};
  std::mutex mutex_;
  std::string arm_ip_;
  std::function<int64_t()> now_;
  UdpSample sample_{};
  bool pending_ = false;
};

// SDK 和 ROS 消息对部分数组使用不同容量。按源数组的静态长度复制，
// 保留默认初始化的消息尾部，从而兼容已有的 12 项 ROS 接口。
template<class T, size_t SourceSize, size_t TargetSize>
void copy_sdk_field(const T (& source)[SourceSize], std::array<T, TargetSize> & target)
{
  static_assert(SourceSize <= TargetSize, "ROS array cannot represent SDK field");
  std::copy(std::begin(source), std::end(source), target.begin());
}

inline rm_ros_interfaces::msg::Rmplusbase plus_base_message(const rm_plus_base_info_t & source)
{
  rm_ros_interfaces::msg::Rmplusbase result;
  result.manu = sdk_string(source.manu);
  result.hv = sdk_string(source.hv);
  result.sv = sdk_string(source.sv);
  result.bv = sdk_string(source.bv);
  result.type = source.type;
  result.id = source.id;
  result.dof = source.dof;
  result.check = source.check;
  result.bee = source.bee;
  result.force = source.force;
  result.touch = source.touch;
  result.touch_num = source.touch_num;
  result.touch_sw = source.touch_sw;
  result.hand = source.hand;
  copy_sdk_field(source.pos_up, result.pos_up);
  copy_sdk_field(source.pos_low, result.pos_low);
  copy_sdk_field(source.angle_up, result.angle_up);
  copy_sdk_field(source.angle_low, result.angle_low);
  copy_sdk_field(source.speed_up, result.speed_up);
  copy_sdk_field(source.speed_low, result.speed_low);
  copy_sdk_field(source.force_up, result.force_up);
  copy_sdk_field(source.force_low, result.force_low);
  return result;
}

inline rm_ros_interfaces::msg::Rmplusstate plus_state_message(const rm_plus_state_info_t & source)
{
  rm_ros_interfaces::msg::Rmplusstate result;
  result.sys_state = source.sys_state;
  copy_sdk_field(source.dof_state, result.dof_state);
  copy_sdk_field(source.dof_err, result.dof_err);
  copy_sdk_field(source.pos, result.pos);
  copy_sdk_field(source.speed, result.speed);
  copy_sdk_field(source.angle, result.angle);
  copy_sdk_field(source.current, result.current);
  copy_sdk_field(source.normal_force, result.normal_force);
  copy_sdk_field(source.tangential_force, result.tangential_force);
  copy_sdk_field(source.tangential_force_dir, result.tangential_force_dir);
  copy_sdk_field(source.tsa, result.tsa);
  copy_sdk_field(source.tma, result.tma);
  copy_sdk_field(source.touch_data, result.touch_data);
  copy_sdk_field(source.force, result.force);
  return result;
}

}  // namespace rm_driver
#endif  // RM_DRIVER__UDP_FEEDBACK_HPP_
