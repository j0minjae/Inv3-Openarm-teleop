#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pinocchio/spatial/se3.hpp>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

#include "rci_openarm_controller/controller/controller.hpp"
#include "rci_openarm_controller/robot/robot_wrapper.hpp"
#include "rci_openarm_controller/safety/safety_filter.hpp"

namespace rci_real
{
    void validate_arm_side(const std::string & arm_side);

    class OpenArmReal : public rclcpp::Node
    {
    public:
        explicit OpenArmReal(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

    private:
        void ctrl_timer();
        void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg);
        void inv3_pose_callback(geometry_msgs::msg::Pose::SharedPtr msg);
        void enable_callback(std_msgs::msg::Bool::SharedPtr msg);
        void reset_fault_callback(std_msgs::msg::Bool::SharedPtr msg);
        void gripper_cmd_callback(std_msgs::msg::Bool::SharedPtr msg);

        void initialize();
        void run_control_step(const rclcpp::Time & now);
        void reanchor_inputs();
        void publish_command(const Eigen::VectorXd & command_q);
        void publish_trajectory(const Eigen::VectorXd & command_q);
        void publish_position_command(const Eigen::VectorXd & command_q);
        void publish_tracking(const pinocchio::SE3 & target);
        void publish_safety_state(const rci_safety::SafetyOutput & output);
        void log_input_pose(const geometry_msgs::msg::Pose & msg, bool initial_sample);
        std::string format_vector(const Eigen::VectorXd & value) const;
        Eigen::VectorXd flatten_qdes(const std::vector<Eigen::VectorXd> & qdes_list) const;
        pinocchio::SE3 pose_msg_to_target(const geometry_msgs::msg::Pose & msg) const;
        bool joint_state_recent(const rclcpp::Time & now) const;
        bool input_recent(const rclcpp::Time & now) const;
        std::vector<std::string> default_joint_names() const;
        std::vector<std::string> default_locked_joints() const;
        std::string default_trajectory_topic() const;
        std::string default_position_command_topic() const;

        rclcpp::TimerBase::SharedPtr timer_;

        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr inv3_pose_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_fault_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gripper_cmd_sub_;

        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_command_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_state_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr oMi_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr target_publisher_;

        std::shared_ptr<rci_robot::OpenArmWrapper> robot_;
        std::shared_ptr<rci_controller::OpenArmController> ctrl_;
        rci_safety::SafetyFilter safety_filter_;

        std::vector<std::string> joint_to_lock_list_;
        std::vector<std::string> joint_names_;

        Eigen::VectorXd q_;
        Eigen::VectorXd v_;

        pinocchio::SE3 target_;
        pinocchio::SE3 target_abs_;
        pinocchio::SE3 init_target_;
        pinocchio::SE3 init_oMi_;
        pinocchio::SE3 oMi_;

        int nq_{0};
        int nv_{0};
        bool robot_pose_captured_{false};
        bool joint_callback_ok_{false};
        bool inv3_ok_{false};
        bool has_abs_{false};
        bool teleop_enabled_{false};
        bool disable_jump_check_{false};
        bool reset_fault_requested_{false};
        bool reanchor_requested_{true};
        rci_safety::SafetyMode last_safety_mode_{rci_safety::SafetyMode::DISABLED};

        rclcpp::Time last_joint_state_time_;
        rclcpp::Time last_input_time_;

        std::string joint_state_topic_;
        std::string trajectory_topic_;
        std::string position_command_topic_;
        std::string command_output_;
        std::string input_topic_;
        std::string arm_side_;
        std::string eef_name_;
        double trajectory_point_time_s_{0.05};
        double input_timeout_s_{0.25};
        double joint_timeout_s_{0.25};
        rci_safety::SafetyLimits safety_limits_;
        static constexpr double kDefaultGripperOpen = 0.044;
        static constexpr double kDefaultGripperClose = 0.0;
        static constexpr double kDefaultGripperMoveDuration = 0.5;
        static constexpr double kGripperLowerLimit = 0.0;
        static constexpr double kGripperUpperLimit = 0.044;
        double gripper_open_position_m_{kDefaultGripperOpen};
        double gripper_close_position_m_{kDefaultGripperClose};
        double gripper_move_duration_s_{kDefaultGripperMoveDuration};
        bool debug_log_input_pose_{false};
        bool debug_log_trajectory_{false};
        int debug_log_period_ms_{500};
    };
}
