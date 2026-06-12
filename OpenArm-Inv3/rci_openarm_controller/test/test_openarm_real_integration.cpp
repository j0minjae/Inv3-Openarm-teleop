#include "rci_openarm_controller/real/real.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <memory>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace
{
class RclcppContext
{
public:
    RclcppContext()
    {
        const char * log_dir = "/tmp/rci_openarm_controller_test_logs";
        (void)mkdir(log_dir, 0777);
        setenv("ROS_LOG_DIR", log_dir, 1);
        setenv("ROS_LOCALHOST_ONLY", "1", 1);

        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }
    }

    ~RclcppContext()
    {
        if (rclcpp::ok())
        {
            rclcpp::shutdown();
        }
    }
};

sensor_msgs::msg::JointState make_left_joint_state(
    const std::vector<double> & positions = std::vector<double>(7, 0.0))
{
    sensor_msgs::msg::JointState msg;
    msg.name = {
        "openarm_left_joint1",
        "openarm_left_joint2",
        "openarm_left_joint3",
        "openarm_left_joint4",
        "openarm_left_joint5",
        "openarm_left_joint6",
        "openarm_left_joint7"
    };
    msg.position = positions;
    msg.velocity.assign(msg.name.size(), 0.0);
    return msg;
}

sensor_msgs::msg::JointState make_incomplete_left_joint_state()
{
    sensor_msgs::msg::JointState msg;
    msg.name = {
        "openarm_left_joint1",
        "openarm_left_joint2",
        "openarm_left_joint3",
        "openarm_left_joint4",
        "openarm_left_joint5",
        "openarm_left_joint6"
    };
    msg.position.assign(msg.name.size(), 0.0);
    msg.velocity.assign(msg.name.size(), 0.0);
    return msg;
}

sensor_msgs::msg::JointState make_shuffled_left_joint_state()
{
    sensor_msgs::msg::JointState msg;
    msg.name = {
        "openarm_left_joint4",
        "openarm_left_joint2",
        "openarm_left_joint7",
        "openarm_left_joint1",
        "openarm_left_joint5",
        "openarm_left_joint3",
        "openarm_left_joint6"
    };
    msg.position = {0.44, 0.22, 0.77, 0.11, 0.55, 0.33, 0.66};
    msg.velocity.assign(msg.name.size(), 0.0);
    return msg;
}

std::vector<double> ordered_shuffled_left_joint_positions()
{
    return {0.11, 0.22, 0.33, 0.44, 0.55, 0.66, 0.77};
}

sensor_msgs::msg::JointState make_right_joint_state(
    const std::vector<double> & positions = std::vector<double>(7, 0.0))
{
    sensor_msgs::msg::JointState msg;
    msg.name = {
        "openarm_right_joint1",
        "openarm_right_joint2",
        "openarm_right_joint3",
        "openarm_right_joint4",
        "openarm_right_joint5",
        "openarm_right_joint6",
        "openarm_right_joint7"
    };
    msg.position = positions;
    msg.velocity.assign(msg.name.size(), 0.0);
    return msg;
}

geometry_msgs::msg::Pose make_identity_pose()
{
    geometry_msgs::msg::Pose msg;
    msg.orientation.w = 1.0;
    return msg;
}

geometry_msgs::msg::Pose make_translated_pose(double x, double y, double z)
{
    auto msg = make_identity_pose();
    msg.position.x = x;
    msg.position.y = y;
    msg.position.z = z;
    return msg;
}

bool starts_with(const std::string & value, const std::string & prefix)
{
    return value.rfind(prefix, 0) == 0;
}
}

TEST(OpenArmRealIntegrationTest, DeclaresConservativeSafetyDefaults)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 50),
        rclcpp::Parameter("teleop_enabled_on_start", false)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);

    EXPECT_DOUBLE_EQ(real_node->get_parameter("safety.arm_blend_time_s").as_double(), 1.5);
    EXPECT_DOUBLE_EQ(real_node->get_parameter("safety.max_position_step_rad").as_double(), 0.005);
    EXPECT_DOUBLE_EQ(real_node->get_parameter("safety.max_velocity_rad_s").as_double(), 0.2);
    EXPECT_DOUBLE_EQ(real_node->get_parameter("safety.max_acceleration_rad_s2").as_double(), 0.5);
    EXPECT_FALSE(real_node->get_parameter("debug.log_input_pose").as_bool());
    EXPECT_FALSE(real_node->get_parameter("debug.log_trajectory").as_bool());
    EXPECT_EQ(real_node->get_parameter("debug.log_period_ms").as_int(), 500);
}

TEST(OpenArmRealIntegrationTest, PublishesWaitingForJointStateBeforeFeedback)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_integration_observer");

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (rclcpp::ok() && safety_state.empty() && std::chrono::steady_clock::now() < deadline)
    {
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)safety_sub;

    ASSERT_FALSE(safety_state.empty());
    EXPECT_EQ(safety_state, "DISABLED: waiting for joint state");
}

TEST(OpenArmRealIntegrationTest, DoesNotPublishTrajectoryWhileTeleopDisabled)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_disabled_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);

    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&trajectory_count](const trajectory_msgs::msg::JointTrajectory::SharedPtr)
        {
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "DISABLED: teleop disabled");
}

TEST(OpenArmRealIntegrationTest, PublishesHoldTrajectoryWhenEnabledWithoutInputPose)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_hold_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const std::vector<double> measured_positions{
        0.01, -0.02, 0.03, -0.04, 0.05, -0.06, 0.07
    };
    auto measured_feedback = make_left_joint_state(measured_positions);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 && std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_positions.size());
    EXPECT_EQ(last_trajectory.points[0].positions, measured_positions);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.sec, 0);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.nanosec, 50000000u);
}

TEST(OpenArmRealIntegrationTest, PublishesForwardPositionCommandWhenConfigured)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("command_output", "forward_position")
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_forward_position_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    std_msgs::msg::Float64MultiArray last_command;
    size_t command_count = 0;
    auto command_sub = observer->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/left_forward_position_controller/commands",
        10,
        [&last_command, &command_count](const std_msgs::msg::Float64MultiArray::SharedPtr msg)
        {
            last_command = *msg;
            ++command_count;
        });

    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&trajectory_count](const trajectory_msgs::msg::JointTrajectory::SharedPtr)
        {
            ++trajectory_count;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const auto graph_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (rclcpp::ok() &&
        observer->get_publishers_info_by_topic("/left_forward_position_controller/commands").empty() &&
        std::chrono::steady_clock::now() < graph_deadline)
    {
        executor.spin_some(std::chrono::milliseconds(20));
    }

    ASSERT_FALSE(
        observer->get_publishers_info_by_topic("/left_forward_position_controller/commands").empty());
    EXPECT_TRUE(
        observer->get_publishers_info_by_topic("/left_joint_trajectory_controller/joint_trajectory").empty());

    const std::vector<double> measured_positions{
        0.01, -0.02, 0.03, -0.04, 0.05, -0.06, 0.07
    };
    auto measured_feedback = make_left_joint_state(measured_positions);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && command_count == 0 && std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)command_sub;
    (void)trajectory_sub;

    ASSERT_GT(command_count, 0u);
    EXPECT_EQ(trajectory_count, 0u);
    EXPECT_EQ(last_command.data, measured_positions);
}

TEST(OpenArmRealIntegrationTest, PublishesGripperOpenTrajectoryWhenCommandIsTrue)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 50),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("gripper.open_position_m", 0.031),
        rclcpp::Parameter("gripper.close_position_m", 0.006),
        rclcpp::Parameter("gripper.move_duration_s", 0.25)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_gripper_observer");

    auto gripper_cmd_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_inverse3/left/gripper_command",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto gripper_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_gripper_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    std_msgs::msg::Bool open_msg;
    open_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 && std::chrono::steady_clock::now() < deadline)
    {
        gripper_cmd_pub->publish(open_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)gripper_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(last_trajectory.joint_names, std::vector<std::string>{"openarm_left_finger_joint1"});
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].velocities.size(), 1u);
    EXPECT_DOUBLE_EQ(last_trajectory.points[0].positions[0], 0.031);
    EXPECT_DOUBLE_EQ(last_trajectory.points[0].velocities[0], 0.0);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.sec, 0);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.nanosec, 250000000u);
}

TEST(OpenArmRealIntegrationTest, PublishesTrajectoryWhenEnabledWithValidInputPose)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("safety.arm_blend_time_s", 0.001),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_teleop_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto pose_pub = observer->create_publisher<geometry_msgs::msg::Pose>(
        "/rci_inverse3/left/tip_pose",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    auto input_pose = make_identity_pose();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() &&
        !(trajectory_count > 0 &&
        (starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))) &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        pose_pub->publish(input_pose);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_TRUE(starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))
        << safety_state;
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_feedback.name.size());
    for (const double position : last_trajectory.points[0].positions)
    {
        EXPECT_TRUE(std::isfinite(position));
    }
    EXPECT_EQ(last_trajectory.points[0].time_from_start.sec, 0);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.nanosec, 50000000u);
}

TEST(OpenArmRealIntegrationTest, HoldsTrajectoryAfterInputPoseTimeout)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("safety.input_timeout_s", 0.05),
        rclcpp::Parameter("safety.arm_blend_time_s", 0.001),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_input_timeout_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto pose_pub = observer->create_publisher<geometry_msgs::msg::Pose>(
        "/rci_inverse3/left/tip_pose",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    auto input_pose = make_identity_pose();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto teleop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() &&
        !(trajectory_count > 0 &&
        (starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))) &&
        std::chrono::steady_clock::now() < teleop_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        pose_pub->publish(input_pose);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    ASSERT_GT(trajectory_count, 0u);
    ASSERT_TRUE(starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))
        << safety_state;

    const size_t trajectory_count_before_timeout = trajectory_count;
    safety_state.clear();

    const auto timeout_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "HOLD") &&
        std::chrono::steady_clock::now() < timeout_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_GT(trajectory_count, trajectory_count_before_timeout);
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_feedback.name.size());
    for (const double position : last_trajectory.points[0].positions)
    {
        EXPECT_TRUE(std::isfinite(position));
    }
}

TEST(OpenArmRealIntegrationTest, FaultsAfterJointStateTimeout)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("safety.joint_timeout_s", 0.05),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_joint_timeout_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&trajectory_count](const trajectory_msgs::msg::JointTrajectory::SharedPtr)
        {
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto hold_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "HOLD") &&
        std::chrono::steady_clock::now() < hold_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    ASSERT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    const size_t trajectory_count_before_timeout = trajectory_count;
    safety_state.clear();

    const auto fault_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "FAULT") &&
        std::chrono::steady_clock::now() < fault_deadline)
    {
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(safety_state, "FAULT: joint state timeout");
    EXPECT_GT(trajectory_count, trajectory_count_before_timeout);
}

TEST(OpenArmRealIntegrationTest, ResetFaultReturnsToHoldWithValidJointState)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("safety.joint_timeout_s", 0.05),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_reset_fault_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);
    auto reset_fault_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/reset_fault",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const std::vector<double> measured_positions{
        0.01, -0.02, 0.03, -0.04, 0.05, -0.06, 0.07
    };
    auto measured_feedback = make_left_joint_state(measured_positions);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;
    std_msgs::msg::Bool reset_msg;
    reset_msg.data = true;

    const auto hold_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "HOLD") &&
        std::chrono::steady_clock::now() < hold_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    ASSERT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    safety_state.clear();

    const auto fault_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "FAULT") &&
        std::chrono::steady_clock::now() < fault_deadline)
    {
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_EQ(safety_state, "FAULT: joint state timeout");
    const size_t trajectory_count_before_reset = trajectory_count;
    safety_state.clear();

    const auto reset_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "HOLD") &&
        std::chrono::steady_clock::now() < reset_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        reset_fault_pub->publish(reset_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_GT(trajectory_count, trajectory_count_before_reset);
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_positions.size());
    EXPECT_EQ(last_trajectory.points[0].positions, measured_positions);
}

TEST(OpenArmRealIntegrationTest, IgnoresIncompleteJointStateWithoutPublishingTrajectory)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_incomplete_joint_state_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&trajectory_count](const trajectory_msgs::msg::JointTrajectory::SharedPtr)
        {
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto incomplete_feedback = make_incomplete_left_joint_state();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
        incomplete_feedback.header.stamp = observer->now();
        joint_state_pub->publish(incomplete_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "DISABLED: waiting for joint state");
}

TEST(OpenArmRealIntegrationTest, MapsShuffledJointStateByNameBeforeHolding)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_shuffled_joint_state_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto shuffled_feedback = make_shuffled_left_joint_state();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        shuffled_feedback.header.stamp = observer->now();
        joint_state_pub->publish(shuffled_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_EQ(last_trajectory.joint_names, make_left_joint_state().name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), 7u);
    EXPECT_EQ(last_trajectory.points[0].positions, ordered_shuffled_left_joint_positions());
}

TEST(OpenArmRealIntegrationTest, UsesRightArmTopicsAndJointNamesWhenConfigured)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "right"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_right_arm_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/right_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/right/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const std::vector<double> measured_positions{
        -0.01, 0.02, -0.03, 0.04, -0.05, 0.06, -0.07
    };
    auto measured_feedback = make_right_joint_state(measured_positions);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_positions.size());
    EXPECT_EQ(last_trajectory.points[0].positions, measured_positions);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.sec, 0);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.nanosec, 50000000u);
}

TEST(OpenArmRealIntegrationTest, RejectsRawCommandJumpFromLargeInputPose)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("safety.max_raw_command_jump_rad", 1e-9),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_raw_jump_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto pose_pub = observer->create_publisher<geometry_msgs::msg::Pose>(
        "/rci_inverse3/left/tip_pose",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    auto initial_pose = make_identity_pose();
    auto jumped_pose = make_translated_pose(0.5, 0.0, 0.0);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto init_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && !starts_with(safety_state, "HOLD") &&
        std::chrono::steady_clock::now() < init_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        pose_pub->publish(initial_pose);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    ASSERT_FALSE(safety_state.empty());
    safety_state.clear();

    const auto jump_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && safety_state != "HOLD: raw command jump rejected" &&
        std::chrono::steady_clock::now() < jump_deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        pose_pub->publish(jumped_pose);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    EXPECT_EQ(safety_state, "HOLD: raw command jump rejected");
    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_feedback.name.size());
    for (const double position : last_trajectory.points[0].positions)
    {
        EXPECT_TRUE(std::isfinite(position));
    }
}

TEST(OpenArmRealIntegrationTest, PublishesTrajectoryOnConfiguredTrajectoryTopic)
{
    RclcppContext context;

    const std::string configured_trajectory_topic = "/test_left_controller/joint_trajectory";

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("trajectory_topic", configured_trajectory_topic),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_configured_trajectory_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t configured_trajectory_count = 0;
    auto configured_trajectory_sub =
        observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        configured_trajectory_topic,
        10,
        [&last_trajectory, &configured_trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++configured_trajectory_count;
        });

    size_t default_trajectory_count = 0;
    auto default_trajectory_sub =
        observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&default_trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr)
        {
            ++default_trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && configured_trajectory_count == 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)configured_trajectory_sub;
    (void)default_trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(configured_trajectory_count, 0u);
    EXPECT_EQ(default_trajectory_count, 0u);
    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_feedback.name.size());
}

TEST(OpenArmRealIntegrationTest, UsesConfiguredInputTopicForPoseCommands)
{
    RclcppContext context;

    const std::string configured_input_topic = "/test_inverse3/left/tip_pose";

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("input_topic", configured_input_topic),
        rclcpp::Parameter("safety.arm_blend_time_s", 0.001),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_configured_input_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto pose_pub = observer->create_publisher<geometry_msgs::msg::Pose>(
        configured_input_topic,
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    auto input_pose = make_identity_pose();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() &&
        !(trajectory_count > 0 &&
        (starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))) &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        pose_pub->publish(input_pose);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_TRUE(starts_with(safety_state, "ARMING") || starts_with(safety_state, "TELEOP"))
        << safety_state;
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_feedback.name.size());
    for (const double position : last_trajectory.points[0].positions)
    {
        EXPECT_TRUE(std::isfinite(position));
    }
}

TEST(OpenArmRealIntegrationTest, UsesConfiguredJointStateTopicForFeedback)
{
    RclcppContext context;

    const std::string configured_joint_state_topic = "/test_joint_states";

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("joint_state_topic", configured_joint_state_topic),
        rclcpp::Parameter("trajectory_point_time_s", 0.05)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_configured_joint_state_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        configured_joint_state_topic,
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    std::string safety_state;
    auto safety_sub = observer->create_subscription<std_msgs::msg::String>(
        "/rci_teleop/left/safety_state",
        10,
        [&safety_state](const std_msgs::msg::String::SharedPtr msg)
        {
            safety_state = msg->data;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    const std::vector<double> measured_positions{
        0.07, 0.06, 0.05, 0.04, 0.03, 0.02, 0.01
    };
    auto measured_feedback = make_left_joint_state(measured_positions);
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;
    (void)safety_sub;

    ASSERT_GT(trajectory_count, 0u);
    EXPECT_EQ(safety_state, "HOLD: waiting for valid teleop input");
    EXPECT_EQ(last_trajectory.joint_names, measured_feedback.name);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    ASSERT_EQ(last_trajectory.points[0].positions.size(), measured_positions.size());
    EXPECT_EQ(last_trajectory.points[0].positions, measured_positions);
}

TEST(OpenArmRealIntegrationTest, ConvertsTrajectoryPointTimeSecondsToRosDuration)
{
    RclcppContext context;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("arm_side", "left"),
        rclcpp::Parameter("control_period_ms", 5),
        rclcpp::Parameter("teleop_enabled_on_start", false),
        rclcpp::Parameter("trajectory_point_time_s", 1.25)
    });

    auto real_node = std::make_shared<rci_real::OpenArmReal>(options);
    auto observer = std::make_shared<rclcpp::Node>("openarm_real_trajectory_time_observer");

    auto joint_state_pub = observer->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states",
        10);
    auto enable_pub = observer->create_publisher<std_msgs::msg::Bool>(
        "/rci_teleop/enable",
        10);

    trajectory_msgs::msg::JointTrajectory last_trajectory;
    size_t trajectory_count = 0;
    auto trajectory_sub = observer->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/left_joint_trajectory_controller/joint_trajectory",
        10,
        [&last_trajectory, &trajectory_count](
            const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
        {
            last_trajectory = *msg;
            ++trajectory_count;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(real_node);
    executor.add_node(observer);

    auto measured_feedback = make_left_joint_state();
    std_msgs::msg::Bool enable_msg;
    enable_msg.data = true;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rclcpp::ok() && trajectory_count == 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        measured_feedback.header.stamp = observer->now();
        joint_state_pub->publish(measured_feedback);
        enable_pub->publish(enable_msg);
        executor.spin_some(std::chrono::milliseconds(20));
    }

    executor.remove_node(observer);
    executor.remove_node(real_node);
    (void)trajectory_sub;

    ASSERT_GT(trajectory_count, 0u);
    ASSERT_EQ(last_trajectory.points.size(), 1u);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.sec, 1);
    EXPECT_EQ(last_trajectory.points[0].time_from_start.nanosec, 250000000u);
}
