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
#include "rm_driver/joint_command.hpp"

using rm_driver::copy_joint_command;
using rm_driver::set_force_position_joints;

TEST(JointCommand, ChecksBothAxisCountsBeforeWriting)
{
  float target[7]{};
  EXPECT_FALSE(copy_joint_command({1}, 7, 7, 2, target));
  EXPECT_FALSE(copy_joint_command(std::vector<float>(7), 6, 7, 2, target));
  EXPECT_FALSE(copy_joint_command(std::vector<float>(5), 5, 5, 2, target));
  EXPECT_TRUE(copy_joint_command(std::vector<float>(7, 3), 6, 6, 2, target));
  EXPECT_EQ(target[5], 6);
  EXPECT_EQ(target[6], 0);
  EXPECT_TRUE(copy_joint_command(std::vector<float>(7, 4), 7, 7, 2, target));
  EXPECT_EQ(target[6], 8);
}

TEST(JointCommand, ForcePositionRequiresExactJointCountOnlyInJointMode)
{
  float target[7]{};
  EXPECT_FALSE(set_force_position_joints(0, std::vector<float>(8), 7, target));
  EXPECT_FALSE(set_force_position_joints(0, {}, 7, target));
  EXPECT_FALSE(set_force_position_joints(2, {}, 7, target));
  EXPECT_TRUE(set_force_position_joints(1, {}, 7, target));
  EXPECT_TRUE(set_force_position_joints(1, std::vector<float>(8, 4), 7, target));
  EXPECT_EQ(target[0], 0);
  EXPECT_TRUE(set_force_position_joints(0, std::vector<float>(7, 3), 7, target));
  EXPECT_EQ(target[6], 3);
}
