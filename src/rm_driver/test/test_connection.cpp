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
#include <string>
#include <vector>

#include "rm_driver/connection.hpp"

namespace
{

struct FakeSdk
{
  rm_robot_handle failed{-1};
  rm_robot_handle connected{1};
  rm_robot_handle * next_handle = nullptr;
  int init_result = 0;
  int initializations = 0;
  bool receiver_running = false;
  int attempts = 0;
  int shutdowns = 0;
  std::vector<rm_robot_handle *> released;

  int rm_init(rm_thread_mode_e mode)
  {
    EXPECT_EQ(mode, RM_TRIPLE_MODE_E);
    if (++initializations == 1 && init_result == 0) {
      receiver_running = true;
    }
    return init_result;
  }
  int rm_destroy()
  {
    ++shutdowns;
    receiver_running = false;
    return 0;
  }
  rm_robot_handle * rm_create_robot_arm(const char *, int)
  {
    ++attempts;
    return receiver_running ? next_handle : nullptr;
  }
  int rm_delete_robot_arm(rm_robot_handle * handle)
  {
    released.push_back(handle);
    return 0;
  }
};

TEST(RobotConnection, RetriesNullAndNegativeHandlesWithoutExposingThem) {
  FakeSdk sdk;
  rm_driver::SdkRuntime<FakeSdk> runtime(sdk);
  {
    rm_driver::RobotConnection<FakeSdk> connection(sdk);
    EXPECT_EQ(connection.try_open("127.0.0.1", 8080), nullptr);
    EXPECT_TRUE(sdk.released.empty());

    sdk.next_handle = &sdk.failed;
    EXPECT_EQ(connection.try_open("127.0.0.1", 8080), nullptr);
    ASSERT_EQ(sdk.released.size(), 1u);
    EXPECT_EQ(sdk.released.front(), &sdk.failed);

    sdk.next_handle = &sdk.connected;
    EXPECT_EQ(connection.try_open("127.0.0.1", 8080), &sdk.connected);
    EXPECT_EQ(sdk.attempts, 3);
    EXPECT_EQ(sdk.released.size(), 1u);
  }
  ASSERT_EQ(sdk.released.size(), 2u);
  EXPECT_EQ(sdk.released.back(), &sdk.connected);
}

TEST(RobotConnection, FailedReconnectDoesNotReusePreviousSession) {
  FakeSdk sdk;
  rm_driver::SdkRuntime<FakeSdk> runtime(sdk);
  sdk.next_handle = &sdk.connected;
  {
    rm_driver::RobotConnection<FakeSdk> first(sdk);
    ASSERT_EQ(first.try_open("127.0.0.1", 8080), &sdk.connected);
  }
  EXPECT_EQ(sdk.shutdowns, 0);
  sdk.next_handle = nullptr;
  {
    rm_driver::RobotConnection<FakeSdk> second(sdk);
    EXPECT_EQ(second.try_open("127.0.0.1", 8080), nullptr);
  }
  ASSERT_EQ(sdk.released.size(), 1u);
  EXPECT_EQ(sdk.released.front(), &sdk.connected);
  EXPECT_EQ(sdk.shutdowns, 0);
}

TEST(RobotConnection, SdkInitializationFailureAbortsBeforeOpening) {
  FakeSdk sdk;
  sdk.init_result = -1;
  EXPECT_THROW({rm_driver::SdkRuntime<FakeSdk> runtime(sdk);}, std::runtime_error);
  EXPECT_EQ(sdk.attempts, 0);
  EXPECT_EQ(sdk.shutdowns, 0);
}

TEST(RobotConnection, ReconnectedRobotRetainsTheProcessSdkReceiver) {
  FakeSdk sdk;
  sdk.next_handle = &sdk.connected;
  {
    rm_driver::SdkRuntime<FakeSdk> runtime(sdk);
    {
      rm_driver::RobotConnection<FakeSdk> first(sdk);
      ASSERT_EQ(first.try_open("127.0.0.1", 8080), &sdk.connected);
    }
    rm_driver::RobotConnection<FakeSdk> next(sdk);
    EXPECT_EQ(next.try_open("127.0.0.1", 8080), &sdk.connected);
    EXPECT_TRUE(sdk.receiver_running);
    EXPECT_EQ(sdk.initializations, 1);
  }
  EXPECT_EQ(sdk.shutdowns, 1);
  EXPECT_FALSE(sdk.receiver_running);
  EXPECT_EQ(sdk.released.size(), 2u);
}

TEST(RobotConnection, RequiresPositiveSdkHandleId) {
  FakeSdk sdk;
  rm_driver::SdkRuntime<FakeSdk> runtime(sdk);
  rm_robot_handle unassigned{0};
  sdk.next_handle = &unassigned;
  rm_driver::RobotConnection<FakeSdk> connection(sdk);
  EXPECT_EQ(connection.try_open("127.0.0.1", 8080), nullptr);
  ASSERT_EQ(sdk.released.size(), 1u);
  EXPECT_EQ(sdk.released.front(), &unassigned);
}

TEST(UdpConfiguration, CopiesOnlyCompleteIpv4Addresses) {
  rm_realtime_push_config_t config{};
  ASSERT_TRUE(rm_driver::set_udp_address(config, "255.255.255.255"));
  EXPECT_STREQ(config.ip, "255.255.255.255");
  for (const std::string & invalid : std::vector<std::string>{
      "", "127.0.0", "256.0.0.1", "localhost", "::1",
      std::string("127.0.0.1\0x", 11), std::string(sizeof(config.ip), 'x')})
  {
    EXPECT_FALSE(rm_driver::set_udp_address(config, invalid));
    EXPECT_STREQ(config.ip, "255.255.255.255");
  }
  ASSERT_TRUE(rm_driver::set_udp_address(config, "0.0.0.0"));
  EXPECT_STREQ(config.ip, "0.0.0.0");
}

TEST(UdpConfiguration, ReconnectRestoresOnlySuccessfulRuntimeChanges) {
  rm_driver::RealtimePushSettings settings;
  rm_realtime_push_config_t defaults{};
  ASSERT_TRUE(rm_driver::set_udp_address(defaults, "127.0.0.1"));
  defaults.port = 8089;
  defaults.cycle = 1;
  auto initial = settings.for_connection(defaults);
  EXPECT_STREQ(initial.ip, defaults.ip);
  EXPECT_EQ(initial.port, defaults.port);
  EXPECT_EQ(settings.apply(initial, [](const auto &) {return 0;}), 0);

  auto updated = defaults;
  ASSERT_TRUE(rm_driver::set_udp_address(updated, "192.0.2.1"));
  updated.cycle = 3;
  updated.port = 9000;
  updated.custom_config.lift_state = 1;
  updated.custom_config.plus_state = 1;
  EXPECT_EQ(settings.apply(updated, [](const auto &) {return 0;}), 0);
  EXPECT_NE(settings.apply(defaults, [](const auto &) {return -1;}), 0);

  auto restored = settings.for_connection(defaults);
  EXPECT_STREQ(restored.ip, updated.ip);
  EXPECT_EQ(restored.port, updated.port);
  EXPECT_EQ(restored.cycle, updated.cycle);
  EXPECT_EQ(restored.custom_config.lift_state, 1);
  EXPECT_EQ(restored.custom_config.plus_state, 1);
}

}  // namespace

TEST(Connection, SdkStringsRequireSpaceForTerminatorAndRejectEmbeddedNulls)
{
  char field[4]{};
  ASSERT_TRUE(rm_driver::set_sdk_string(field, "abc"));
  EXPECT_STREQ(field, "abc");
  EXPECT_FALSE(rm_driver::set_sdk_string(field, "abcd"));
  EXPECT_FALSE(rm_driver::set_sdk_string(field, std::string("a\0b", 3)));
  EXPECT_STREQ(field, "abc");
  ASSERT_TRUE(rm_driver::set_sdk_string(field, ""));
  EXPECT_STREQ(field, "");
}
