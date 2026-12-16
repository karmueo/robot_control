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
#include <array>
#include <cstdio>
#include <vector>
#include "rm_driver/keepout.hpp"

TEST(Keepout, ChecksZMinimumReadbackIndependentlyFromXMinimum) {
  rm_fence_config_t fence{};
  fence.form = 1;
  fence.cube = {-.31f, .42f, -.13f, .24f, -.05f, .16f};
  auto actual = fence;
  EXPECT_TRUE(rm_driver::same_box(fence, actual));
  actual.cube.z_min_limit = actual.cube.x_min_limit;
  EXPECT_FALSE(rm_driver::same_box(fence, actual));
}

TEST(Keepout, ExistingToolMustContainEntireRequestedSphere) {
  rm_envelope_balls_list_t existing{}, required{};
  required.size = existing.size = 1;
  required.balls[0].radius = .05f;
  existing.balls[0].radius = .07f;
  existing.balls[0].x = .01f;
  EXPECT_TRUE(rm_driver::covers(existing, required));
  existing.balls[0].x = .04f;
  EXPECT_FALSE(rm_driver::covers(existing, required));
}

namespace
{
struct Request
{
  std::array<double, 3> minimum{-.31, -.13, -.05}, maximum{.42, .24, .16};
  std::string tool_name = "camera";
  std::vector<double> spheres{0., 0., .12, .05};
};

struct FakeFence
{
  rm_electronic_fence_enable_t state{};
  rm_fence_config_t box{};
  rm_envelope_balls_list_t balls{};
  rm_envelope_balls_list_t read() {return balls;}
  void install(rm_envelope_balls_list_t in) {++writes; balls = in;}
  bool broken_z = false;
  bool reads_outside_mode = false;
  int writes = 0;

  int rm_get_electronic_fence_enable(rm_robot_handle *, rm_electronic_fence_enable_t * out)
  {
    *out = state;
    if (reads_outside_mode) {out->in_out_side = 1;}
    return 0;
  }
  int rm_set_electronic_fence_enable(rm_robot_handle *, rm_electronic_fence_enable_t in)
  {
    ++writes; state = in; return 0;
  }
  int rm_set_electronic_fence_config(rm_robot_handle *, rm_fence_config_t in)
  {
    ++writes; box = in; return 0;
  }
  int rm_get_electronic_fence_config(rm_robot_handle *, rm_fence_config_t * out)
  {
    *out = box;
    if (broken_z) {out->cube.z_min_limit = box.cube.x_min_limit;}
    return 0;
  }
  int rm_get_tool_envelope(rm_robot_handle *, const char *, rm_envelope_balls_list_t * out)
  {
    *out = balls; return 0;
  }
  int rm_set_tool_envelope(rm_robot_handle *, rm_envelope_balls_list_t in)
  {
    ++writes; balls = in; return 0;
  }
};
}  // namespace

TEST(Keepout, StartupEnablesTheTeachPendantBoxAndIsIdempotent) {
  FakeFence sdk;
  sdk.box.form = 1;
  sdk.box.cube = {-2.0f, .45f, -2.0f, .22f, 0.0f, 2.0f};
  const auto configured = sdk.box;

  rm_driver::enable_configured_box_fence(sdk, nullptr);
  EXPECT_TRUE(sdk.state.enable_state);
  EXPECT_EQ(sdk.state.in_out_side, 0);
  EXPECT_EQ(sdk.state.effective_region, 0);
  EXPECT_TRUE(rm_driver::same_box(configured, sdk.box));
  EXPECT_EQ(sdk.writes, 1);

  rm_driver::enable_configured_box_fence(sdk, nullptr);
  EXPECT_EQ(sdk.writes, 1);
}

TEST(Keepout, StartupRejectsInvalidBoxOrConflictingEnabledModeWithoutWriting) {
  FakeFence sdk;
  EXPECT_THROW(rm_driver::enable_configured_box_fence(sdk, nullptr), std::runtime_error);
  sdk.box.form = 1;
  EXPECT_THROW(rm_driver::enable_configured_box_fence(sdk, nullptr), std::runtime_error);
  sdk.box.cube = {-2.0f, .45f, -2.0f, .22f, 0.0f, 2.0f};
  sdk.state = {true, 1, 0};
  EXPECT_THROW(rm_driver::enable_configured_box_fence(sdk, nullptr), std::runtime_error);
  EXPECT_EQ(sdk.writes, 0);
}

TEST(Keepout, StartupChecksReadbackAfterEnabling) {
  FakeFence sdk;
  sdk.box.form = 1;
  sdk.box.cube = {-2.0f, .45f, -2.0f, .22f, 0.0f, 2.0f};
  sdk.reads_outside_mode = true;
  EXPECT_THROW(rm_driver::enable_configured_box_fence(sdk, nullptr), std::runtime_error);
  EXPECT_EQ(sdk.writes, 1);
}

TEST(Keepout, StartupRejectsBoxThatChangesDuringEnable) {
  struct ChangingFence : FakeFence
  {
    int rm_set_electronic_fence_enable(
      rm_robot_handle * handle,
      rm_electronic_fence_enable_t requested)
    {
      box.cube.y_max_limit += .1f;
      return FakeFence::rm_set_electronic_fence_enable(handle, requested);
    }
  } sdk;
  sdk.box.form = 1;
  sdk.box.cube = {-2.0f, .45f, -2.0f, .22f, 0.0f, 2.0f};
  EXPECT_THROW(rm_driver::enable_configured_box_fence(sdk, nullptr), std::runtime_error);
  EXPECT_EQ(sdk.writes, 1);
}

TEST(Keepout, FirstRequestInstallsAndLaterRequestsOnlyVerify) {
  FakeFence sdk;
  Request req;
  rm_driver::verify_fence(sdk, nullptr, req, true, sdk);
  ASSERT_EQ(sdk.writes, 3);
  EXPECT_TRUE(sdk.state.enable_state);
  EXPECT_EQ(sdk.state.in_out_side, 0);
  EXPECT_EQ(sdk.state.effective_region, 0);
  rm_driver::verify_fence(sdk, nullptr, req, false, sdk);
  EXPECT_EQ(sdk.writes, 3);
  sdk.state.enable_state = false;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, false, sdk), std::runtime_error);
  EXPECT_EQ(sdk.writes, 3);
}

TEST(Keepout, DoNotReplaceConflictingFenceOrTool) {
  FakeFence sdk;
  Request req;
  sdk.state = {true, 0, 0};
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, true, sdk), std::runtime_error);
  sdk.state.enable_state = false;
  sdk.balls.size = 1;
  sdk.balls.balls[0].radius = .001;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, true, sdk), std::runtime_error);
  EXPECT_EQ(sdk.writes, 0);
}

TEST(Keepout, RejectsOutsideOrEndEffectorOnlyModeEvenWithMatchingBox) {
  FakeFence sdk;
  Request req;
  rm_driver::verify_fence(sdk, nullptr, req, true, sdk);
  const int initial_writes = sdk.writes;
  sdk.state = {true, 1, 0};
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, true, sdk), std::runtime_error);
  sdk.state = {true, 0, 1};
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, true, sdk), std::runtime_error);
  EXPECT_EQ(sdk.writes, initial_writes);
}

TEST(Keepout, RejectsNewlyEnabledFenceThatReadsBackAsOutside) {
  FakeFence sdk;
  sdk.reads_outside_mode = true;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, Request{}, true, sdk), std::runtime_error);
}

TEST(Keepout, FailedReadbackCannotEnableFence) {
  FakeFence sdk;
  sdk.broken_z = true;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, Request{}, true, sdk), std::runtime_error);
  EXPECT_FALSE(sdk.state.enable_state);
}

TEST(Keepout, ChecksFirmwareForRealMode) {
  EXPECT_FALSE(rm_driver::fence_firmware("V1.6.6"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.6.7-beta"));
  EXPECT_TRUE(rm_driver::fence_firmware("V1.6.7"));
  EXPECT_TRUE(rm_driver::fence_firmware("V1.10.0"));
}

TEST(Keepout, RecognizesSdkBuildHashesWithoutRelaxingReleaseChecks) {
  // RM75-BI 原始回包分开返回 version 和 commit_id，API2 1.1.7 将其拼接。
  EXPECT_TRUE(rm_driver::fence_firmware("V1.7.4-355fb1b"));
  EXPECT_TRUE(rm_driver::fence_firmware("V1.7.4-c30d45c"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.6.6-355fb1b"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.7.4-preview"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.7.4-c30d45cz"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.7.4-beta-c30d45c"));
  EXPECT_FALSE(rm_driver::fence_firmware("V1.7.4-"));
}

namespace
{
struct InstallationRequest
{
  std::string tool_name = "camera";
  std::array<double, 6> base_from_world{};
  std::array<double, 3> install_deg{};
};

struct InstallationSdk
{
  int mode = 1;
  int rm_get_robot_info(rm_robot_handle *, rm_robot_info_t * out)
  {
    out->arm_model = RM_MODEL_RM_75_E;
    out->arm_dof = 7;
    out->robot_controller_version = 3;
    return 0;
  }
  int rm_get_arm_software_info(rm_robot_handle *, rm_arm_software_version_t * out)
  {
    std::snprintf(out->plan_info.version, sizeof(out->plan_info.version), "V1.7.1");
    std::snprintf(out->ctrl_info.version, sizeof(out->ctrl_info.version), "V1.7.1");
    return 0;
  }
  int rm_get_arm_run_mode(rm_robot_handle *, int * out) {*out = mode; return 0;}
  int rm_get_install_pose(rm_robot_handle *, float * x, float * y, float * z)
  {
    *x = *y = *z = 0; return 0;
  }
  int rm_get_given_work_frame(rm_robot_handle *, const char * name, rm_pose_t * out)
  {
    EXPECT_STREQ(name, "World");
    *out = {}; return 0;
  }
  int rm_get_current_tool_frame(rm_robot_handle *, rm_frame_t * out)
  {
    std::snprintf(out->frame_name, sizeof(out->frame_name), "camera"); return 0;
  }
};
}  // namespace

TEST(Keepout, EachRequestRevalidatesWorldToolInstallationAndMode) {
  InstallationSdk sdk;
  InstallationRequest request;
  EXPECT_NO_THROW(rm_driver::verify_installation(sdk, nullptr, request));
  request.install_deg[1] = 30.;
  EXPECT_THROW(rm_driver::verify_installation(sdk, nullptr, request), std::runtime_error);
  request.install_deg[1] = 0.;
  request.base_from_world[2] = .1;
  EXPECT_THROW(rm_driver::verify_installation(sdk, nullptr, request), std::runtime_error);
  request.base_from_world[2] = 0.;
  request.tool_name = "changed";
  EXPECT_THROW(rm_driver::verify_installation(sdk, nullptr, request), std::runtime_error);
  request.tool_name = "camera";
  sdk.mode = 0;
  EXPECT_THROW(rm_driver::verify_installation(sdk, nullptr, request), std::runtime_error);
}

TEST(Keepout, MalformedFirmwareFailsClosed) {
  EXPECT_FALSE(rm_driver::fence_firmware("V1.-7.0"));
  const char truncated[6] = {'V', '1', '.', '7', '.', '1'};
  EXPECT_FALSE(rm_driver::fence_firmware(truncated));
}

TEST(Keepout, UnnamedToolUsesEffectiveEnvelopeAndRejectsItsLoss) {
  FakeFence sdk, active;
  Request req;
  req.tool_name.clear();
  rm_driver::verify_fence(sdk, nullptr, req, true, active);
  EXPECT_EQ(active.writes, 1);
  EXPECT_EQ(sdk.balls.size, 0);
  active.balls = {};
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, false, active), std::runtime_error);
}
TEST(Keepout, NamedEnvelopeAloneCannotPass) {
  FakeFence sdk, active;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, Request{}, true, active), std::runtime_error);
  EXPECT_FALSE(sdk.state.enable_state);
}

TEST(Keepout, IncompleteActiveEnvelopeIsNeverReplaced) {
  FakeFence sdk, active;
  Request req;
  req.tool_name.clear();
  active.balls.size = 1;
  active.balls.balls[0].radius = .001f;
  EXPECT_THROW(rm_driver::verify_fence(sdk, nullptr, req, true, active), std::runtime_error);
  EXPECT_EQ(active.writes, 0);
  EXPECT_FALSE(sdk.state.enable_state);
}

TEST(Keepout, NoErrorCanBeEmptyOrASingleZero) {
  rm_err_t err{};
  EXPECT_TRUE(rm_driver::no_arm_error(err));
  err.err_len = 1;
  EXPECT_TRUE(rm_driver::no_arm_error(err));
  err.err[0] = 4100;
  EXPECT_FALSE(rm_driver::no_arm_error(err));
  err.err[0] = 0;
  err.err_len = 2;
  err.err[1] = 4100;
  EXPECT_FALSE(rm_driver::no_arm_error(err));
}
