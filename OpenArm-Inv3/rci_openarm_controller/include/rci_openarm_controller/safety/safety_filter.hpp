#pragma once

#include <string>

#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"

namespace rci_safety
{
    enum class SafetyMode
    {
        DISABLED,
        HOLD,
        ARMING,
        TELEOP,
        FAULT
    };

    struct SafetyLimits
    {
        double input_timeout_s{0.25};
        double joint_timeout_s{0.25};
        double arm_blend_time_s{1.5};
        double max_position_step_rad{0.005};
        double max_velocity_rad_s{0.2};
        double max_acceleration_rad_s2{0.5};
        double max_raw_command_jump_rad{0.35};
    };

    struct SafetyInput
    {
        rclcpp::Time now;
        Eigen::VectorXd current_q;
        Eigen::VectorXd raw_q;
        bool teleop_enabled{false};
        bool joint_state_ok{false};
        bool input_ok{false};
        bool raw_command_ok{false};
        bool reset_fault{false};
    };

    struct SafetyOutput
    {
        Eigen::VectorXd command_q;
        SafetyMode mode{SafetyMode::DISABLED};
        bool allow_publish{false};
        std::string reason;
    };

    class SafetyFilter
    {
    public:
        explicit SafetyFilter(const SafetyLimits & limits = SafetyLimits());

        SafetyOutput update(const SafetyInput & input);
        void reset(const Eigen::VectorXd & current_q);
        void set_limits(const SafetyLimits & limits);

        SafetyMode mode() const;
        static const char * mode_name(SafetyMode mode);

    private:
        SafetyOutput hold(const SafetyInput & input, const std::string & reason);
        SafetyOutput fault(const SafetyInput & input, const std::string & reason);
        Eigen::VectorXd limit_step(const Eigen::VectorXd & desired, const SafetyInput & input, double dt);
        bool valid_vector(const Eigen::VectorXd & value) const;

        SafetyLimits limits_;
        SafetyMode mode_{SafetyMode::DISABLED};
        Eigen::VectorXd last_command_q_;
        Eigen::VectorXd last_raw_q_;
        Eigen::VectorXd last_command_velocity_;
        Eigen::VectorXd arm_start_q_;
        rclcpp::Time last_update_time_;
        rclcpp::Time arm_start_time_;
        bool command_initialized_{false};
        bool raw_initialized_{false};
    };
}
