#pragma once

// RCLCPP
#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

// ROS MSGS
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose.hpp"


// Eigen : Linear Algebra
#include <Eigen/QR>
#include <Eigen/Dense>

// Logger
#include "rci_openarm_controller/utils/logger.hpp"

// RobotWrapper
#include "rci_openarm_controller/robot/robot_wrapper.hpp"

// IK Solver
#include "rci_openarm_controller/solver/ik_solver.hpp"

// Math
#include "rci_openarm_controller/utils/math.hpp"

// Trajectory
#include "rci_openarm_controller/trajectory/se3_traj.hpp"

// Controller
#include "rci_openarm_controller/controller/controller.hpp"

namespace rci_simulator
{
    class OpenArm_Simulator : public rclcpp::Node
    {
    public:
        OpenArm_Simulator();
        std::shared_ptr<rci_robot::OpenArmWrapper> robot_;
        std::shared_ptr<rci_ik_solver::IkSolver> ik_solver_;
        std::shared_ptr<rci_trajectory::SE3CubicTrajectory> se3_traj_l_;
        std::shared_ptr<rci_trajectory::SE3CubicTrajectory> se3_traj_r_;
        std::shared_ptr<rci_controller::OpenArmController> ctrl_;

        std::vector<std::string> joint_to_lock_list_ = {
            "openarm_left_finger_joint1",
            "openarm_left_finger_joint2",
            "openarm_right_finger_joint1",
            "openarm_right_finger_joint2"
        };

    private:
        // Timer
        void ctrl_timer();
        rclcpp::TimerBase::SharedPtr timer_;

        // Pinocchio
        pinocchio::Model model_;
        pinocchio::Data data_;

        // ROS Publisher and Subscriber
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr ar_sensor_sub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr oMi_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr target_publisher_;

        // Robot Data
        Eigen::VectorXd q_, v_;

        // Target
        pinocchio::SE3 target_l_;
        pinocchio::SE3 target_r_;

        // EEF
        pinocchio::SE3 oMi_l_;
        pinocchio::SE3 oMi_r_;

        int nq_, nv_;
        bool init_;

        // Callback
        bool joint_callback_ok_;
        void joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg);
        void ar_sensor_callback(geometry_msgs::msg::PoseArray::SharedPtr msg);

        // Inverse3
        // 1. Subscribers
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr inv3_left_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr inv3_right_sub_;

        // 2. Callbacks
        void inv3_left_callback(geometry_msgs::msg::Pose::SharedPtr msg);
        void inv3_right_callback(geometry_msgs::msg::Pose::SharedPtr msg);

        // 3. Flags and Init Poses
        bool inv3_l_ok_ = false;
        bool inv3_r_ok_ = false;

        pinocchio::SE3 init_target_l_; // 햅틱 장치 초기 위치 (Left)
        pinocchio::SE3 init_target_r_; // 햅틱 장치 초기 위치 (Right)

        pinocchio::SE3 init_oMi_l_;    // 로봇 초기 위치 (Left)
        pinocchio::SE3 init_oMi_r_;    // 로봇 초기 위치 (Right)

        void initialize();
        void publish(std::vector<Eigen::VectorXd> qdes_list);
        void tracking_publish(const pinocchio::SE3& t_l, const pinocchio::SE3& t_r);
    };
}
