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

inline bool set_udp_address(rm_realtime_push_config_t & config, const std::string & ip)
{
  in_addr parsed{};
  if (ip.size() >= sizeof(config.ip) || ip.find('\0') != std::string::npos ||
    inet_pton(AF_INET, ip.c_str(), &parsed) != 1)
  {
    return false;
  }
  std::memcpy(config.ip, ip.c_str(), ip.size() + 1);
  return true;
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
