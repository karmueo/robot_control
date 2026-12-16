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

// RM75 electronic fence and protected MoveJ checks. SDK distances are metres.
#pragma once

#include <algorithm>
#include <limits>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>

#include "rm_driver/rm_define.h"

namespace rm_driver
{
inline void require_guard(bool condition, const char * reason)
{
  if (!condition) {throw std::runtime_error(reason);}
}

inline bool near(double actual, double expected, double tolerance)
{
  return std::isfinite(actual) && std::isfinite(expected) &&
         std::abs(actual - expected) <= tolerance;
}

inline bool no_arm_error(const rm_err_t & status)
{
  return status.err_len == 0 || (status.err_len == 1 && status.err[0] == 0);
}

inline bool same_box(const rm_fence_config_t & a, const rm_fence_config_t & b)
{
  const auto & x = a.cube;
  const auto & y = b.cube;
  return a.form == 1 && b.form == 1 &&
         near(x.x_min_limit, y.x_min_limit, 1e-6) && near(x.x_max_limit, y.x_max_limit, 1e-6) &&
         near(x.y_min_limit, y.y_min_limit, 1e-6) && near(x.y_max_limit, y.y_max_limit, 1e-6) &&
         near(x.z_min_limit, y.z_min_limit, 1e-6) && near(x.z_max_limit, y.z_max_limit, 1e-6);
}

constexpr rm_electronic_fence_enable_t whole_arm_inside{true, 0, 0};

inline bool whole_arm_inside_enabled(const rm_electronic_fence_enable_t & state)
{
  return state.enable_state && state.in_out_side == whole_arm_inside.in_out_side &&
         state.effective_region == whole_arm_inside.effective_region;
}

template<class SDK>
void enable_configured_box_fence(SDK & sdk, rm_robot_handle * handle)
{
  const auto check_sdk = [](int result, const char * operation) {
      if (result != 0) {
        throw std::runtime_error(
                std::string("Electronic fence startup: ") + operation +
                " failed, SDK " + std::to_string(result));
      }
    };
  rm_fence_config_t configured{};
  check_sdk(sdk.rm_get_electronic_fence_config(handle, &configured), "read current configuration");
  const auto valid_range = [](float lower, float upper) {
      return std::isfinite(lower) && std::isfinite(upper) && lower < upper;
    };
  const auto & box = configured.cube;
  require_guard(
    configured.form == 1 && valid_range(box.x_min_limit, box.x_max_limit) &&
    valid_range(box.y_min_limit, box.y_max_limit) && valid_range(box.z_min_limit, box.z_max_limit),
    "Electronic fence startup: apply a valid cuboid in the teach pendant first");

  rm_electronic_fence_enable_t state{};
  check_sdk(sdk.rm_get_electronic_fence_enable(handle, &state), "read state");
  if (!state.enable_state) {
    check_sdk(sdk.rm_set_electronic_fence_enable(handle, whole_arm_inside), "enable");
    check_sdk(sdk.rm_get_electronic_fence_enable(handle, &state), "read state after enable");

    rm_fence_config_t confirmed{};
    check_sdk(
      sdk.rm_get_electronic_fence_config(
        handle,
        &confirmed), "read configuration after enable");
    require_guard(
      same_box(
        configured,
        confirmed), "Electronic fence startup: cuboid changed during enable");
  }
  require_guard(
    whole_arm_inside_enabled(state),
    "Electronic fence startup: controller did not confirm whole-arm inside mode");
}

inline bool covers(const rm_envelope_balls_list_t & actual, const rm_envelope_balls_list_t & needed)
{
  if (actual.size < 1 || actual.size > 5) {return false;}
  for (int i = 0; i < needed.size; ++i) {
    const auto & a = needed.balls[i];
    bool found = false;
    for (int j = 0; j < actual.size; ++j) {
      const auto & b = actual.balls[j];
      double d = std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
      found |= std::isfinite(b.radius) && d + a.radius <= b.radius + 1e-7;
    }
    if (!found) {return false;}
  }
  return true;
}

template<std::size_t N>
bool fence_firmware(const char (& version)[N])
{
  const auto length = strnlen(version, N);
  if (length == N) {return false;}
  std::string release(version, length);
  const auto dash = release.find('-');
  if (dash != std::string::npos) {
    // API2 can append the controller's seven-digit hexadecimal commit_id.
    const auto hash = release.substr(dash + 1);
    if (hash.size() != 7 || hash.find_first_not_of("0123456789abcdef") != std::string::npos) {
      return false;
    }
    release.resize(dash);
  }
  if (release.size() < 6 || release[0] != 'V' ||
    !std::all_of(
      release.begin() + 1, release.end(), [](char c) {
        return (c >= '0' && c <= '9') || c == '.';
      })) {return false;}
  unsigned major, minor, patch;
  char extra;
  return std::sscanf(release.c_str(), "V%3u.%3u.%3u%c", &major, &minor, &patch, &extra) == 3 &&
         major == 1 && std::make_pair(minor, patch) >= std::make_pair(6u, 7u);
}

template<class SDK>
void verify_fence_support(SDK & sdk, rm_robot_handle * handle)
{
  rm_robot_info_t info{};
  rm_arm_software_version_t version{};
  require_guard(
    !sdk.rm_get_robot_info(handle, &info) && info.arm_model == RM_MODEL_RM_75_E &&
    info.arm_dof == 7 && info.robot_controller_version == 3, "requires RM75 Gen3");
  require_guard(
    !sdk.rm_get_arm_software_info(handle, &version) &&
    fence_firmware(version.plan_info.version) && fence_firmware(version.ctrl_info.version),
    "unverified real-mode fence firmware (requires V1.6.7 or later)");
}

template<class SDK, class Request>
void verify_installation(SDK & sdk, rm_robot_handle * handle, const Request & req)
{
  verify_fence_support(sdk, handle);
  int mode = -1;
  require_guard(!sdk.rm_get_arm_run_mode(handle, &mode) && mode == 1, "requires real mode");
  float install[3];
  require_guard(
    !sdk.rm_get_install_pose(
      handle, install, install + 1,
      install + 2), "installation unreadable");
  for (int i = 0; i < 3; ++i) {
    require_guard(near(install[i], req.install_deg[i], 1e-4), "installation changed");
  }
  rm_pose_t pose{};
  require_guard(!sdk.rm_get_given_work_frame(handle, "World", &pose), "World frame unavailable");
  const double actual[] = {pose.position.x, pose.position.y, pose.position.z,
    pose.euler.rx, pose.euler.ry, pose.euler.rz};
  for (int i = 0; i < 6; ++i) {
    require_guard(near(actual[i], req.base_from_world[i], 1e-6), "base / World transform mismatch");
  }
  rm_frame_t tool{};
  require_guard(
    !sdk.rm_get_current_tool_frame(handle, &tool) &&
    tool.frame_name[0] && strnlen(
      tool.frame_name,
      sizeof(tool.frame_name)) < sizeof(tool.frame_name) &&
    (req.tool_name.empty() || req.tool_name == tool.frame_name),
    "active tool mismatch");
}

template<class SDK, class Request, class ActiveEnvelope>
void verify_fence(
  SDK & sdk, rm_robot_handle * handle, const Request & req, bool allow_setup,
  ActiveEnvelope & active)
{
  rm_fence_config_t desired{};
  desired.form = 1;
  for (int i = 0; i < 3; ++i) {
    require_guard(
      std::abs(req.minimum[i]) <= std::numeric_limits<float>::max() &&
      std::abs(req.maximum[i]) <= std::numeric_limits<float>::max() &&
      req.minimum[i] < req.maximum[i], "invalid box");
  }
  desired.cube =
  {static_cast<float>(req.minimum[0]), static_cast<float>(req.maximum[0]),
    static_cast<float>(req.minimum[1]),
    static_cast<float>(req.maximum[1]), static_cast<float>(req.minimum[2]),
    static_cast<float>(req.maximum[2])};
  rm_electronic_fence_enable_t state{};
  rm_fence_config_t actual{};
  auto read_box = [&] {
      return !sdk.rm_get_electronic_fence_config(handle, &actual) && same_box(desired, actual);
    };
  require_guard(!sdk.rm_get_electronic_fence_enable(handle, &state), "fence state unreadable");
  if (state.enable_state) {
    require_guard(
      whole_arm_inside_enabled(state) && read_box(),
      "active fence conflicts with whole-arm inside fence");
  } else {require_guard(allow_setup, "fence disabled during calibration");}

  rm_envelope_balls_list_t needed{}, current{};
  require_guard(
    !req.spheres.empty() && req.spheres.size() <= 20 && req.spheres.size() % 4 == 0 &&
    req.tool_name.size() <= 10, "invalid tool envelope");
  needed.size = req.spheres.size() / 4;
  std::snprintf(needed.tool_name, sizeof(needed.tool_name), "%s", req.tool_name.c_str());
  for (int i = 0; i < needed.size; ++i) {
    const auto * p = &req.spheres[4 * i];
    require_guard(
      std::all_of(
        p, p + 4, [](double x) {
          return std::abs(
            x) <= std::numeric_limits<float>::max();
        }) && p[3] > 0,
      "invalid envelope sphere");
    auto & ball = needed.balls[i];
    ball.x = p[0]; ball.y = p[1]; ball.z = p[2]; ball.radius = p[3];
    std::snprintf(ball.name, sizeof(ball.name), "tool%d", i + 1);
  }
  if (!req.tool_name.empty()) {
    auto read_named = [&] {
        require_guard(
          !sdk.rm_get_tool_envelope(handle, req.tool_name.c_str(), &current),
          "named tool envelope unreadable");
      };
    read_named();
    if (allow_setup && current.size == 0) {
      require_guard(!sdk.rm_set_tool_envelope(handle, needed), "named tool envelope setup failed");
      read_named();
    }
    require_guard(covers(current, needed), "named tool envelope incomplete");
  }
  current = active.read();
  if (allow_setup && req.tool_name.empty() && current.size == 0) {
    active.install(needed);
    current = active.read();
  }
  require_guard(covers(current, needed), "active tool envelope incomplete");
  if (!state.enable_state) {
    require_guard(
      !sdk.rm_set_electronic_fence_config(handle, desired) && read_box(),
      "fence setup/readback failed");
    require_guard(
      !sdk.rm_set_electronic_fence_enable(
        handle,
        whole_arm_inside), "fence enable failed");
  }
  require_guard(
    !sdk.rm_get_electronic_fence_enable(handle, &state) && whole_arm_inside_enabled(
      state) && read_box(),
    "whole-arm inside fence readback failed");
  require_guard(covers(active.read(), needed), "active tool envelope changed");
}
}  // namespace rm_driver
