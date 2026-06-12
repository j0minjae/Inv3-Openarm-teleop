#include "rci_openarm_controller/safety/safety_filter.hpp"

#include <algorithm>
#include <cmath>

namespace rci_safety
{
    SafetyFilter::SafetyFilter(const SafetyLimits & limits)
    : limits_(limits)
    {
    }

    void SafetyFilter::set_limits(const SafetyLimits & limits)
    {
        limits_ = limits;
    }

    SafetyMode SafetyFilter::mode() const
    {
        return mode_;
    }

    const char * SafetyFilter::mode_name(SafetyMode mode)
    {
        switch (mode)
        {
            case SafetyMode::DISABLED:
                return "DISABLED";
            case SafetyMode::HOLD:
                return "HOLD";
            case SafetyMode::ARMING:
                return "ARMING";
            case SafetyMode::TELEOP:
                return "TELEOP";
            case SafetyMode::FAULT:
                return "FAULT";
        }
        return "UNKNOWN";
    }

    void SafetyFilter::reset(const Eigen::VectorXd & current_q)
    {
        if (!valid_vector(current_q))
        {
            command_initialized_ = false;
            raw_initialized_ = false;
            mode_ = SafetyMode::HOLD;
            return;
        }

        last_command_q_ = current_q;
        last_raw_q_ = current_q;
        last_command_velocity_ = Eigen::VectorXd::Zero(current_q.size());
        arm_start_q_ = current_q;
        command_initialized_ = true;
        raw_initialized_ = true;
        mode_ = SafetyMode::HOLD;
    }

    SafetyOutput SafetyFilter::update(const SafetyInput & input)
    {
        SafetyOutput output;
        output.mode = mode_;

        if (!valid_vector(input.current_q))
        {
            return fault(input, "invalid current joint state");
        }

        if (!command_initialized_ || last_command_q_.size() != input.current_q.size())
        {
            reset(input.current_q);
        }

        if (input.reset_fault && mode_ == SafetyMode::FAULT)
        {
            reset(input.current_q);
        }

        if (!input.teleop_enabled)
        {
            mode_ = SafetyMode::DISABLED;
            output.command_q = input.current_q;
            output.mode = mode_;
            output.reason = "teleop disabled";
            output.allow_publish = false;
            return output;
        }

        if (!input.joint_state_ok)
        {
            return fault(input, "joint state timeout");
        }

        if (mode_ == SafetyMode::FAULT)
        {
            return fault(input, "fault latched");
        }

        if (!input.input_ok || !input.raw_command_ok || !valid_vector(input.raw_q) ||
            input.raw_q.size() != input.current_q.size())
        {
            return hold(input, "waiting for valid teleop input");
        }

        if (raw_initialized_ && last_raw_q_.size() == input.raw_q.size())
        {
            const double raw_jump = (input.raw_q - last_raw_q_).lpNorm<Eigen::Infinity>();
            if (raw_jump > limits_.max_raw_command_jump_rad)
            {
                return hold(input, "raw command jump rejected");
            }
        }
        last_raw_q_ = input.raw_q;
        raw_initialized_ = true;

        if (mode_ == SafetyMode::DISABLED || mode_ == SafetyMode::HOLD)
        {
            mode_ = SafetyMode::ARMING;
            arm_start_q_ = input.current_q;
            arm_start_time_ = input.now;
            last_command_q_ = input.current_q;
            last_command_velocity_ = Eigen::VectorXd::Zero(input.current_q.size());
        }

        double dt = 0.01;
        if (last_update_time_.nanoseconds() != 0)
        {
            dt = std::clamp((input.now - last_update_time_).seconds(), 0.001, 0.05);
        }
        last_update_time_ = input.now;

        Eigen::VectorXd desired = input.raw_q;
        if (mode_ == SafetyMode::ARMING)
        {
            const double elapsed = std::max(0.0, (input.now - arm_start_time_).seconds());
            const double alpha = std::clamp(elapsed / limits_.arm_blend_time_s, 0.0, 1.0);
            desired = (1.0 - alpha) * arm_start_q_ + alpha * input.raw_q;

            if (alpha >= 1.0)
            {
                mode_ = SafetyMode::TELEOP;
            }
        }

        const Eigen::VectorXd command = limit_step(desired, input, dt);
        last_command_q_ = command;

        output.command_q = command;
        output.mode = mode_;
        output.reason = (mode_ == SafetyMode::ARMING) ? "arming blend" : "teleop active";
        output.allow_publish = true;
        return output;
    }

    SafetyOutput SafetyFilter::hold(const SafetyInput & input, const std::string & reason)
    {
        mode_ = SafetyMode::HOLD;

        SafetyOutput output;
        output.mode = mode_;
        output.reason = reason;
        output.allow_publish = input.joint_state_ok;
        output.command_q = command_initialized_ ? last_command_q_ : input.current_q;

        if (valid_vector(input.current_q) && output.command_q.size() != input.current_q.size())
        {
            output.command_q = input.current_q;
        }

        if (valid_vector(output.command_q))
        {
            last_command_q_ = output.command_q;
        }

        return output;
    }

    SafetyOutput SafetyFilter::fault(const SafetyInput & input, const std::string & reason)
    {
        mode_ = SafetyMode::FAULT;

        SafetyOutput output;
        output.mode = mode_;
        output.reason = reason;
        output.allow_publish = command_initialized_;
        output.command_q = command_initialized_ ? last_command_q_ : input.current_q;
        return output;
    }

    Eigen::VectorXd SafetyFilter::limit_step(
        const Eigen::VectorXd & desired,
        const SafetyInput & input,
        double dt)
    {
        Eigen::VectorXd command = desired;
        const Eigen::VectorXd delta = desired - last_command_q_;

        for (int i = 0; i < command.size(); ++i)
        {
            const double max_step = std::min(
                limits_.max_position_step_rad,
                limits_.max_velocity_rad_s * dt);
            const double limited_delta = std::clamp(delta(i), -max_step, max_step);
            command(i) = last_command_q_(i) + limited_delta;
        }

        if (last_command_velocity_.size() == command.size())
        {
            Eigen::VectorXd velocity = (command - last_command_q_) / dt;
            for (int i = 0; i < velocity.size(); ++i)
            {
                const double dv = velocity(i) - last_command_velocity_(i);
                const double max_dv = limits_.max_acceleration_rad_s2 * dt;
                velocity(i) = last_command_velocity_(i) + std::clamp(dv, -max_dv, max_dv);
                velocity(i) = std::clamp(velocity(i), -limits_.max_velocity_rad_s, limits_.max_velocity_rad_s);
            }
            command = last_command_q_ + velocity * dt;
            last_command_velocity_ = velocity;
        }

        (void)input;
        return command;
    }

    bool SafetyFilter::valid_vector(const Eigen::VectorXd & value) const
    {
        if (value.size() == 0)
        {
            return false;
        }

        for (int i = 0; i < value.size(); ++i)
        {
            if (!std::isfinite(value(i)))
            {
                return false;
            }
        }
        return true;
    }
}
