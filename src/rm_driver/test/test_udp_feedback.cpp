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

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <thread>

#include "rm_driver/udp_feedback.hpp"

using rm_driver::UdpFeedback;
using rm_driver::UdpSample;

namespace
{
constexpr char kArmIp[] = "192.0.2.1";

rm_realtime_arm_joint_state_t feedback_frame(const char * ip = kArmIp)
{
  rm_realtime_arm_joint_state_t frame{};
  std::snprintf(frame.arm_ip, sizeof(frame.arm_ip), "%s", ip);
  return frame;
}
}  // namespace

TEST(UdpFeedback, InvalidFramesDoNotCreateOrRefreshASample)
{
  UdpFeedback feedback;
  UdpSample sample;
  int64_t stamp = 10;
  feedback.activate(kArmIp, [&] {return stamp;});
  auto frame = feedback_frame();
  frame.errCode = -3;
  feedback.push(frame);
  EXPECT_FALSE(feedback.take(sample));

  frame.errCode = 0;
  frame.joint_status.joint_position[0] = 42;
  stamp = 20;
  feedback.push(frame);
  frame.errCode = -3;
  frame.joint_status.joint_position[0] = 0;
  stamp = 30;
  feedback.push(frame);
  ASSERT_TRUE(feedback.take(sample));
  EXPECT_EQ(sample.stamp_ns, 20);
  EXPECT_EQ(sample.frame.joint_status.joint_position[0], 42);
  EXPECT_FALSE(feedback.take(sample));
}

TEST(UdpFeedback, CopiesTheLatestCompleteFrameAndItsReceiptTimeTogether)
{
  UdpFeedback feedback;
  int64_t stamp = 0;
  feedback.activate(kArmIp, [&] {return stamp;});
  std::atomic<bool> finished{false};
  std::thread writer([&] {
      for (int i = 1; i <= 20000; ++i) {
        auto frame = feedback_frame();
        frame.joint_status.joint_position[6] = i;
        frame.liftState.height = i;
        frame.expandState.joint_id = i % 6;
        frame.plus_state_info.force[5] = i;
        stamp = i;
        feedback.push(frame);
      }
      finished.store(true);
    });

  UdpSample sample;
  int64_t last_stamp = 0;
  auto read_sample = [&] {
      if (feedback.take(sample)) {
        EXPECT_GT(sample.stamp_ns, last_stamp);
        last_stamp = sample.stamp_ns;
        EXPECT_EQ(sample.frame.joint_status.joint_position[6], last_stamp);
        EXPECT_EQ(sample.frame.liftState.height, last_stamp);
        EXPECT_EQ(sample.frame.expandState.joint_id, last_stamp % 6);
        EXPECT_EQ(sample.frame.plus_state_info.force[5], last_stamp);
      }
    };
  while (!finished.load()) {
    read_sample();
  }
  writer.join();
  read_sample();
  EXPECT_EQ(last_stamp, 20000);
}

TEST(UdpFeedback, ReconnectionDropsPendingFeedbackFromThePreviousController)
{
  UdpFeedback feedback;
  auto frame = feedback_frame();
  UdpSample sample;
  feedback.push(frame);
  EXPECT_FALSE(feedback.take(sample));

  int old_clock_calls = 0;
  feedback.activate(kArmIp, [&] {++old_clock_calls; return 100;});
  feedback.push(frame);
  feedback.deactivate();
  feedback.push(frame);
  EXPECT_FALSE(feedback.take(sample));
  EXPECT_EQ(old_clock_calls, 1);

  int new_clock_calls = 0;
  feedback.activate("192.0.2.2", [&] {++new_clock_calls; return 200;});
  feedback.push(frame);
  EXPECT_FALSE(feedback.take(sample));
  EXPECT_EQ(new_clock_calls, 0);

  feedback.push(feedback_frame("192.0.2.2"));
  ASSERT_TRUE(feedback.take(sample));
  EXPECT_EQ(sample.stamp_ns, 200);
  EXPECT_EQ(new_clock_calls, 1);
  EXPECT_EQ(old_clock_calls, 1);
}

TEST(UdpFeedback, MapsEndEffectorFieldsWithinTheirSdkBounds)
{
  rm_plus_base_info_t base{};
  std::fill(std::begin(base.manu), std::end(base.manu), 'M');
  base.type = 3;
  base.pos_up[5] = 51;
  base.pos_low[5] = 52;
  base.angle_up[5] = 53;
  base.angle_low[5] = 54;
  base.speed_up[5] = 55;
  base.speed_low[5] = 56;
  base.force_up[5] = 57;
  base.force_low[5] = 58;
  const auto message = rm_driver::plus_base_message(base);
  EXPECT_EQ(message.manu, "MMMMMMMMMM");
  EXPECT_EQ(message.type, 3);
  EXPECT_EQ(message.pos_up[5], 51);
  EXPECT_EQ(message.pos_low[5], 52);
  EXPECT_EQ(message.angle_up[5], 53);
  EXPECT_EQ(message.angle_low[5], 54);
  EXPECT_EQ(message.speed_up[5], 55);
  EXPECT_EQ(message.speed_low[5], 56);
  EXPECT_EQ(message.force_up[5], 57);
  EXPECT_EQ(message.force_low[5], 58);
  EXPECT_TRUE(
    std::all_of(
      message.pos_up.begin() + 6, message.pos_up.end(),
      [](int value) {return value == 0;}));

  rm_plus_state_info_t state{};
  state.dof_state[5] = 61;
  state.dof_err[5] = 62;
  state.pos[5] = 63;
  state.speed[5] = 64;
  state.angle[5] = 65;
  state.current[5] = 66;
  state.force[5] = 67;
  state.tsa[11] = 111;
  state.tma[11] = 112;
  state.normal_force[17] = 171;
  state.tangential_force[17] = 172;
  state.tangential_force_dir[17] = 173;
  state.touch_data[17] = 174;
  const auto report = rm_driver::plus_state_message(state);
  EXPECT_EQ(report.dof_state[5], 61);
  EXPECT_EQ(report.dof_err[5], 62);
  EXPECT_EQ(report.pos[5], 63);
  EXPECT_EQ(report.speed[5], 64);
  EXPECT_EQ(report.angle[5], 65);
  EXPECT_EQ(report.current[5], 66);
  EXPECT_EQ(report.force[5], 67);
  EXPECT_TRUE(
    std::all_of(
      report.force.begin() + 6, report.force.end(),
      [](int value) {return value == 0;}));
  EXPECT_EQ(report.tsa[11], 111u);
  EXPECT_EQ(report.tma[11], 112u);
  EXPECT_EQ(report.normal_force[17], 171);
  EXPECT_EQ(report.tangential_force[17], 172);
  EXPECT_EQ(report.tangential_force_dir[17], 173);
  EXPECT_EQ(report.touch_data[17], 174);
}
