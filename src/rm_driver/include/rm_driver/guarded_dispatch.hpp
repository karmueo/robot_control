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

// Serialize controller command submission, while allowing a stop throughout a guarded
// move.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>

#include "rm_driver/rm_define.h"

namespace rm_driver
{
struct GuardedOutcome
{
  bool success;
  bool unknown;
  std::string reason;
};

class GuardedDispatch
{
public:
  std::uint64_t ticket(std::int64_t issued)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (!connected_ || issued <= last_stop_ns_) {
      throw std::runtime_error("stale or stopped guarded request");
    }
    return generation_;
  }

  void connected()
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    ++generation_;
    connected_ = true;
  }

  void disconnected()
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    ++generation_;
    connected_ = false;
    signal(State::disconnected);
  }

  template<class Stop>
  int stop(std::int64_t stamp, Stop send_stop)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    ++generation_;
    last_stop_ns_ = stamp;
    int code = send_stop();
    signal(code == 0 ? State::stopped : State::stop_failed);
    return code;
  }

  // SDK threads can deliver the event even before nonblocking rm_movej returns.
  void event(const rm_event_push_data_t & event)
  {
    std::lock_guard<std::mutex> lock(event_mutex_);
    if (handle_ == event.handle_id && state_ == State::pending &&
      event.event_type == RM_CURRENT_TRAJECTORY_STATE_E &&
      event.device == 0 && event.trajectory_connect == 0)
    {
      state_ = event.trajectory_state ? State::arrived : State::failed;
      changed_.notify_all();
    }
  }

  template<class Validate, class Submit, class Confirm, class Stop, class Running>
  GuardedOutcome execute(
    std::uint64_t ticket, int handle, std::chrono::duration<double> timeout,
    Validate validate, Submit submit, Confirm confirm, Stop stop,
    Running running)
  {
    std::unique_lock<std::mutex> command(command_mutex_);
    if (ticket != generation_ || !connected_) {
      throw std::runtime_error("guarded move cancelled before submission");
    }
    validate();
    {
      std::lock_guard<std::mutex> lock(event_mutex_);
      handle_ = handle;
      state_ = State::pending;
    }
    const auto start = std::chrono::steady_clock::now();
    std::string failure;
    try {
      const int code = submit();  // Only the nonblocking SDK submission holds the command lock.
      command.unlock();
      if (code != 0) {
        failure = "guarded MoveJ submission failed, SDK " + std::to_string(code);
      } else {
        std::unique_lock<std::mutex> lock(event_mutex_);
        // Compare elapsed time instead of converting an arbitrary ROS timeout
        // into ticks.
        while (state_ == State::pending && running() &&
          std::chrono::steady_clock::now() - start < timeout)
        {
          changed_.wait_for(lock, std::chrono::milliseconds(50));
        }
        if (state_ != State::arrived) {
          failure = "guarded MoveJ arrival unconfirmed";
        } else {
          // An arrival event can precede encoder convergence on Gen3.
          // Bound confirmation by both the original timeout and a settling
          // window.
          const auto settling_end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
          auto within_time = [&] {
              const auto now = std::chrono::steady_clock::now();
              return now - start < timeout && now < settling_end;
            };
          bool confirmed = false;
          while (state_ == State::arrived && running() && within_time()) {
            lock.unlock();  // Controller reads must not block stop/disconnect callbacks.
            const bool reached = confirm();
            lock.lock();
            if (reached && within_time()) {
              confirmed = true;
              break;
            }
            changed_.wait_for(
              lock, std::chrono::milliseconds(30),
              [&] {return state_ != State::arrived;});
          }
          if (!confirmed) {
            failure = "guarded MoveJ final joint readback failed or off target";
          }
        }
      }
    } catch (const std::exception & error) {
      failure = error.what();
    }
    if (!command.owns_lock()) {command.lock();}
    State final_state;
    {
      std::lock_guard<std::mutex> lock(event_mutex_);
      final_state = state_;
      handle_ = -1;
    }
    // A concurrent stop takes precedence over arrival, including one received during
    // readback.
    if (final_state == State::stopped) {
      return GuardedOutcome{false, false, "guarded MoveJ stopped"};
    }
    if (final_state == State::stop_failed) {
      return GuardedOutcome{false, true, "guarded MoveJ stop failed, motion state unknown"};
    }
    if (final_state == State::disconnected) {
      failure = "controller disconnected during guarded MoveJ";
    }
    if (failure.empty()) {
      return GuardedOutcome{true, false, {}};
    }
    const int stop_code = stop();
    return {false, stop_code != 0, failure + ", stop result " + std::to_string(stop_code)};
  }

private:
  enum class State { pending, arrived, failed, stopped, stop_failed, disconnected };

  void signal(State state)
  {
    std::lock_guard<std::mutex> lock(event_mutex_);
    if (handle_ >= 0) {
      state_ = state;
      changed_.notify_all();
    }
  }

  std::mutex command_mutex_;
  std::uint64_t generation_ = 0;
  std::int64_t last_stop_ns_ = 0;
  bool connected_ = true;
  // SDK event callbacks never take the command lock or call back into the SDK.
  std::mutex event_mutex_;
  std::condition_variable changed_;
  int handle_ = -1;
  State state_ = State::pending;
};
}  // namespace rm_driver
