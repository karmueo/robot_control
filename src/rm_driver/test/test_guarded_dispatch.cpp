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

#include <gtest/gtest.h>
#include <chrono>
#include <future>
#include <thread>
#include <vector>
#include "rm_driver/guarded_dispatch.hpp"

using namespace std::chrono_literals;

namespace
{
rm_event_push_data_t arrival(int handle, bool reached = true)
{
  rm_event_push_data_t event{};
  event.handle_id = handle;
  event.event_type = RM_CURRENT_TRAJECTORY_STATE_E;
  event.trajectory_state = reached;
  return event;
}

TEST(GuardedDispatch, StopDuringPreflightCancelsAlreadyCheckedRequest) {
  rm_driver::GuardedDispatch gate;
  auto ticket = gate.ticket(10);
  gate.stop(11, [] {return 0;});
  bool sent = false;
  EXPECT_THROW(
    gate.execute(
      ticket, 7, 1s, [] {}, [&] {sent = true; return 0;},
      [] {return true;}, [] {return 0;}, [] {return true;}), std::runtime_error);
  EXPECT_FALSE(sent);
  EXPECT_THROW(gate.ticket(10), std::runtime_error);
}

TEST(GuardedDispatch, StopDuringSubmissionIsSentAfterMoveAndInterruptsCompletionWait) {
  for (int stop_code : {0, -1}) {
    rm_driver::GuardedDispatch gate;
    auto ticket = gate.ticket(10);
    std::promise<void> checked, stopping, release;
    auto proceed = release.get_future();
    std::vector<std::string> calls;
    std::mutex calls_mutex;
    auto record = [&](const char * name) {
        std::lock_guard<std::mutex> lock(calls_mutex);
        calls.emplace_back(name);
      };
    auto motion = std::async(
      std::launch::async, [&] {
        return gate.execute(
          ticket, 7, 5s,
          [&] {checked.set_value(); proceed.wait();},
          [&] {record("move"); return 0;},
          [] {return false;}, [&] {record("unexpected stop"); return 0;}, [] {return true;});
      });
    checked.get_future().wait();
    auto stop = std::async(
      std::launch::async, [&] {
        stopping.set_value();
        return gate.stop(11, [&] {record("stop"); return stop_code;});
      });
    stopping.get_future().wait();
    EXPECT_EQ(stop.wait_for(50ms), std::future_status::timeout);
    release.set_value();
    EXPECT_EQ(stop.get(), stop_code);
    EXPECT_EQ(motion.wait_for(1s), std::future_status::ready);
    auto outcome = motion.get();
    EXPECT_FALSE(outcome.success);
    EXPECT_EQ(outcome.unknown, stop_code != 0);
    EXPECT_EQ(calls, (std::vector<std::string>{"move", "stop"}));
  }
}

TEST(GuardedDispatch, OnlyFinalJointArrivalForThisHandleCanConfirmTarget) {
  rm_driver::GuardedDispatch gate;
  std::promise<void> submitted;
  auto motion = std::async(
    std::launch::async, [&] {
      return gate.execute(
        gate.ticket(10), 7, 5s, [] {},
        [&] {submitted.set_value(); return 0;},
        [] {return true;}, [] {return -1;}, [] {return true;});
    });
  submitted.get_future().wait();
  auto other = arrival(7);
  other.device = 1;
  gate.event(other);
  other = arrival(7);
  other.trajectory_connect = 1;
  gate.event(other);
  gate.event(arrival(8));
  EXPECT_EQ(motion.wait_for(50ms), std::future_status::timeout);
  gate.event(arrival(7));
  EXPECT_TRUE(motion.get().success);
}

TEST(GuardedDispatch, UnconfirmedArrivalRequiresStopAndReportsFailedStop) {
  rm_driver::GuardedDispatch gate;
  int stops = 0;
  auto outcome = gate.execute(
    gate.ticket(10), 7, 1s, [] {},
    [&] {gate.event(arrival(7)); return 0;},
    [] {return false;}, [&] {++stops; return -2;}, [] {return true;});
  EXPECT_EQ(stops, 1);
  EXPECT_FALSE(outcome.success);
  EXPECT_TRUE(outcome.unknown);
}

TEST(GuardedDispatch, EncoderConvergenceMayFollowArrivalByMoreThan800ms) {
  rm_driver::GuardedDispatch gate;
  const auto start = std::chrono::steady_clock::now();
  auto outcome = gate.execute(
    gate.ticket(10), 7, 2s, [] {},
    [&] {gate.event(arrival(7)); return 0;},
    [&] {return std::chrono::steady_clock::now() - start >= 900ms;},
    [] {ADD_FAILURE() << "stopped during normal settling"; return 0;}, [] {return true;});
  EXPECT_TRUE(outcome.success);
}

TEST(GuardedDispatch, LateEncoderConfirmationCannotExtendRequestTimeout) {
  rm_driver::GuardedDispatch gate;
  int stops = 0;
  auto outcome = gate.execute(
    gate.ticket(10), 7, 20ms, [] {},
    [&] {gate.event(arrival(7)); return 0;},
    [] {std::this_thread::sleep_for(40ms); return true;},
    [&] {++stops; return 0;}, [] {return true;});
  EXPECT_FALSE(outcome.success);
  EXPECT_EQ(stops, 1);
}

TEST(GuardedDispatch, AmbiguousSubmissionFailureAlsoRequiresStop) {
  rm_driver::GuardedDispatch gate;
  int stops = 0;
  auto outcome = gate.execute(
    gate.ticket(10), 7, 1s, [] {}, [] {return -2;},
    [] {return true;}, [&] {++stops; return -1;}, [] {return true;});
  EXPECT_EQ(stops, 1);
  EXPECT_FALSE(outcome.success);
  EXPECT_TRUE(outcome.unknown);
}
TEST(GuardedDispatch, MissingArrivalTimesOutAndStops) {
  rm_driver::GuardedDispatch gate;
  int stops = 0;
  auto outcome = gate.execute(
    gate.ticket(10), 7, 1ms, [] {}, [] {return 0;},
    [] {return true;}, [&] {++stops; return 0;},
    [] {return true;});
  EXPECT_FALSE(outcome.success);
  EXPECT_FALSE(outcome.unknown);
  EXPECT_EQ(stops, 1);
}

TEST(GuardedDispatch, DisconnectWakesWaitAndInvalidatesTickets) {
  rm_driver::GuardedDispatch gate;
  auto ticket = gate.ticket(10);
  std::promise<void> submitted;
  auto motion = std::async(
    std::launch::async, [&] {
      return gate.execute(
        ticket, 7, 5s, [] {}, [&] {submitted.set_value(); return 0;},
        [] {return true;}, [] {return -1;}, [] {return true;});
    });
  submitted.get_future().wait();
  gate.disconnected();
  EXPECT_EQ(motion.wait_for(1s), std::future_status::ready);
  EXPECT_TRUE(motion.get().unknown);
  EXPECT_THROW(gate.ticket(12), std::runtime_error);
  gate.connected();
  EXPECT_THROW(
    gate.execute(
      ticket, 7, 1s, [] {}, [] {return 0;}, [] {return true;},
      [] {return 0;}, [] {return true;}), std::runtime_error);
}
}  // namespace
