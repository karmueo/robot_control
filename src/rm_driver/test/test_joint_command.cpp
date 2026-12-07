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
