#include "rci_openarm_controller/safety/safety_filter.hpp"

#include <gtest/gtest.h>

namespace
{
Eigen::VectorXd constant_q(int size, double value)
{
    return Eigen::VectorXd::Constant(size, value);
}

rci_safety::SafetyInput make_input(const rclcpp::Time & now)
{
    rci_safety::SafetyInput input;
    input.now = now;
    input.current_q = Eigen::VectorXd::Zero(7);
    input.raw_q = Eigen::VectorXd::Zero(7);
    input.teleop_enabled = true;
    input.joint_state_ok = true;
    input.input_ok = true;
    input.raw_command_ok = true;
    return input;
}
}

TEST(SafetyFilterTest, DisabledTeleopDoesNotPublishCommand)
{
    rci_safety::SafetyFilter filter;
    auto input = make_input(rclcpp::Time(1, 0, RCL_ROS_TIME));
    input.teleop_enabled = false;
    input.current_q = constant_q(7, 0.1);
    input.raw_q = constant_q(7, 0.2);

    const auto output = filter.update(input);

    EXPECT_EQ(output.mode, rci_safety::SafetyMode::DISABLED);
    EXPECT_FALSE(output.allow_publish);
    ASSERT_EQ(output.command_q.size(), input.current_q.size());
    EXPECT_TRUE(output.command_q.isApprox(input.current_q));
}

TEST(SafetyFilterTest, MissingJointStateFaults)
{
    rci_safety::SafetyFilter filter;
    auto input = make_input(rclcpp::Time(1, 0, RCL_ROS_TIME));
    input.joint_state_ok = false;

    const auto output = filter.update(input);

    EXPECT_EQ(output.mode, rci_safety::SafetyMode::FAULT);
    EXPECT_EQ(output.reason, "joint state timeout");
}

TEST(SafetyFilterTest, ExcessiveRawCommandJumpHoldsLastCommand)
{
    rci_safety::SafetyLimits limits;
    limits.max_raw_command_jump_rad = 0.35;
    rci_safety::SafetyFilter filter(limits);
    filter.reset(Eigen::VectorXd::Zero(7));

    auto input = make_input(rclcpp::Time(1, 0, RCL_ROS_TIME));
    input.raw_q = constant_q(7, 0.36);

    const auto output = filter.update(input);

    EXPECT_EQ(output.mode, rci_safety::SafetyMode::HOLD);
    EXPECT_TRUE(output.allow_publish);
    ASSERT_EQ(output.command_q.size(), input.current_q.size());
    EXPECT_TRUE(output.command_q.isApprox(Eigen::VectorXd::Zero(7)));
    EXPECT_EQ(output.reason, "raw command jump rejected");
}

TEST(SafetyFilterTest, ArmingCommandRespectsVelocityLimitedStep)
{
    rci_safety::SafetyLimits limits;
    limits.arm_blend_time_s = 0.001;
    limits.max_position_step_rad = 0.015;
    limits.max_velocity_rad_s = 0.6;
    limits.max_acceleration_rad_s2 = 1000.0;
    rci_safety::SafetyFilter filter(limits);
    filter.reset(Eigen::VectorXd::Zero(7));

    auto input = make_input(rclcpp::Time(1, 0, RCL_ROS_TIME));
    input.raw_q = constant_q(7, 0.2);
    (void)filter.update(input);

    input.now = rclcpp::Time(1, 10000000, RCL_ROS_TIME);
    const auto output = filter.update(input);

    ASSERT_EQ(output.command_q.size(), input.current_q.size());
    const double max_delta = output.command_q.lpNorm<Eigen::Infinity>();
    EXPECT_LE(max_delta, limits.max_velocity_rad_s * 0.01 + 1e-12);
    EXPECT_TRUE(output.allow_publish);
}

TEST(SafetyFilterTest, ResetFaultAllowsRearmingWithValidInput)
{
    rci_safety::SafetyFilter filter;
    auto input = make_input(rclcpp::Time(1, 0, RCL_ROS_TIME));
    input.joint_state_ok = false;
    ASSERT_EQ(filter.update(input).mode, rci_safety::SafetyMode::FAULT);

    input.now = rclcpp::Time(1, 10000000, RCL_ROS_TIME);
    input.joint_state_ok = true;
    input.reset_fault = true;
    const auto output = filter.update(input);

    EXPECT_NE(output.mode, rci_safety::SafetyMode::FAULT);
    EXPECT_TRUE(output.allow_publish);
}
