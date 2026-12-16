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

#ifndef RM_DRIVER__CONNECTION_HPP_
#define RM_DRIVER__CONNECTION_HPP_

#include <arpa/inet.h>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>

#include "rm_driver/rm_define.h"

namespace rm_driver
{

// SDK 的收包线程在同一进程中只启动一次，跨控制器连接复用。
template<typename Sdk>
class SdkRuntime
{
public:
  explicit SdkRuntime(Sdk & sdk)
  : sdk_(sdk)
  {
    if (sdk_.rm_init(RM_TRIPLE_MODE_E) != 0) {
      throw std::runtime_error("Failed to initialize the RM SDK");
    }
  }
  SdkRuntime(const SdkRuntime &) = delete;
  SdkRuntime & operator=(const SdkRuntime &) = delete;

  ~SdkRuntime()
  {
    sdk_.rm_destroy();
  }

private:
  Sdk & sdk_;
};

template<typename Sdk>
class RobotConnection
{
public:
  explicit RobotConnection(Sdk & sdk)
  : sdk_(sdk) {}

  RobotConnection(const RobotConnection &) = delete;
  RobotConnection & operator=(const RobotConnection &) = delete;

  ~RobotConnection()
  {
    if (handle_) {
      sdk_.rm_delete_robot_arm(handle_);
    }
  }

  rm_robot_handle * try_open(const std::string & ip, int port)
  {
    if (!handle_) {
      rm_robot_handle * candidate = sdk_.rm_create_robot_arm(ip.c_str(), port);
      if (candidate && candidate->id <= 0) {
        sdk_.rm_delete_robot_arm(candidate);
      } else {
        handle_ = candidate;
      }
    }
    return handle_;
  }

private:
  Sdk & sdk_;
  rm_robot_handle * handle_ = nullptr;
};

template<size_t N>
bool set_sdk_string(char (& destination)[N], const std::string & value)
{
  if (value.size() >= N || value.find('\0') != std::string::npos) {
    return false;
  }
  std::memcpy(destination, value.c_str(), value.size() + 1);
  return true;
}

inline bool set_udp_address(rm_realtime_push_config_t & config, const std::string & ip)
{
  in_addr parsed{};
  if (inet_pton(AF_INET, ip.c_str(), &parsed) != 1) {
    return false;
  }
  return set_sdk_string(config.ip, ip);
}

// 启动参数只在首次连接时生效；发布线程和后续连接复用控制器已接受的配置。
class RealtimePushSettings
{
public:
  template<typename Send>
  int apply(const rm_realtime_push_config_t & requested, Send send)
  {
    const int result = send(requested);
    if (result == 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      applied_ = requested;
      has_applied_ = true;
    }
    return result;
  }

  rm_realtime_push_config_t for_connection(const rm_realtime_push_config_t & defaults) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return has_applied_ ? applied_ : defaults;
  }

  rm_realtime_push_config_t current() const
  {
    return for_connection({});
  }

private:
  mutable std::mutex mutex_;
  rm_realtime_push_config_t applied_{};
  bool has_applied_ = false;
};

}  // namespace rm_driver
#endif  // RM_DRIVER__CONNECTION_HPP_
