#include "rci_openarm_controller/real/real.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <pinocchio/spatial/log.hpp>

namespace rci_real
{
    void validate_arm_side(const std::string & arm_side)
    {
        if (arm_side != "left" && arm_side != "right")
        {
            throw std::invalid_argument("arm_side must be 'left' or 'right'");
        }
    }

    void validate_command_output(const std::string & command_output)
    {
        if (command_output != "trajectory" && command_output != "forward_position")
        {
            throw std::invalid_argument("command_output must be 'trajectory' or 'forward_position'");
        }
    }

    bool file_exists(const std::string & path)
    {
        std::ifstream file(path);
        return file.good();
    }

    std::string source_description_share_from_install_share(const std::string & description_share)
    {
        const std::string install_marker = "/install/";
        const std::size_t marker_pos = description_share.find(install_marker);
        if (marker_pos == std::string::npos)
        {
            return "";
        }
        return description_share.substr(0, marker_pos) + "/src/openarm_description";
    }

    std::string resolve_openarm_urdf(const std::string & description_share)
    {
        const std::string v10_bimanual_urdf =
            "/assets/robot/openarm_v1.0/urdf/robot/openarm_bimanual.urdf";

        const std::string source_description_share =
            source_description_share_from_install_share(description_share);
        if (!source_description_share.empty())
        {
            const std::string source_assets_urdf = source_description_share + v10_bimanual_urdf;
            if (file_exists(source_assets_urdf))
            {
                return source_assets_urdf;
            }
        }

        const std::string installed_assets_urdf = description_share + v10_bimanual_urdf;
        if (file_exists(installed_assets_urdf))
        {
            return installed_assets_urdf;
        }

        const std::string legacy_urdf = description_share + "/urdf/robot/v10.urdf";
        if (file_exists(legacy_urdf))
        {
            return legacy_urdf;
        }

        throw std::invalid_argument(
            "Could not find OpenArm URDF. Checked latest assets openarm_bimanual.urdf and legacy urdf/robot/v10.urdf.");
    }

    OpenArmReal::OpenArmReal(const rclcpp::NodeOptions & options)
    : Node("rci_openarm_real", options)
    {
        arm_side_ = this->declare_parameter<std::string>("arm_side", "left");
        validate_arm_side(arm_side_);

        command_output_ = this->declare_parameter<std::string>("command_output", "trajectory");
        validate_command_output(command_output_);

        joint_state_topic_ = this->declare_parameter<std::string>("joint_state_topic", "/joint_states");
        trajectory_topic_ = this->declare_parameter<std::string>(
            "trajectory_topic",
            default_trajectory_topic());
        position_command_topic_ = this->declare_parameter<std::string>(
            "position_command_topic",
            default_position_command_topic());
        input_topic_ = this->declare_parameter<std::string>(
            "input_topic",
            "/rci_inverse3/" + arm_side_ + "/tip_pose");
        eef_name_ = this->declare_parameter<std::string>(
            "eef_name",
            "openarm_" + arm_side_ + "_joint7");
        trajectory_point_time_s_ = this->declare_parameter<double>("trajectory_point_time_s", 0.05);
        gripper_open_position_m_ = this->declare_parameter<double>(
            "gripper.open_position_m",
            kDefaultGripperOpen);
        gripper_close_position_m_ = this->declare_parameter<double>(
            "gripper.close_position_m",
            kDefaultGripperClose);
        gripper_move_duration_s_ = this->declare_parameter<double>(
            "gripper.move_duration_s",
            kDefaultGripperMoveDuration);
        if (gripper_open_position_m_ < kGripperLowerLimit ||
            gripper_open_position_m_ > kGripperUpperLimit)
        {
            throw std::invalid_argument("gripper.open_position_m must be between 0.0 and 0.044");
        }
        if (gripper_close_position_m_ < kGripperLowerLimit ||
            gripper_close_position_m_ > kGripperUpperLimit)
        {
            throw std::invalid_argument("gripper.close_position_m must be between 0.0 and 0.044");
        }
        if (gripper_close_position_m_ > gripper_open_position_m_)
        {
            throw std::invalid_argument(
                "gripper.close_position_m must be less than or equal to gripper.open_position_m");
        }
        if (gripper_move_duration_s_ <= 0.0)
        {
            throw std::invalid_argument("gripper.move_duration_s must be greater than 0.0");
        }
        RCLCPP_INFO(
            this->get_logger(),
            "[%s Gripper Config] open_position_m=%.4f close_position_m=%.4f move_duration_s=%.3f",
            arm_side_.c_str(),
            gripper_open_position_m_,
            gripper_close_position_m_,
            gripper_move_duration_s_);
        teleop_enabled_ = this->declare_parameter<bool>("teleop_enabled_on_start", false);
        debug_log_input_pose_ = this->declare_parameter<bool>("debug.log_input_pose", false);
        debug_log_trajectory_ = this->declare_parameter<bool>("debug.log_trajectory", false);
        debug_log_period_ms_ = this->declare_parameter<int>("debug.log_period_ms", 500);

        input_timeout_s_ = this->declare_parameter<double>("safety.input_timeout_s", 0.25);
        joint_timeout_s_ = this->declare_parameter<double>("safety.joint_timeout_s", 0.25);

        safety_limits_.input_timeout_s = input_timeout_s_;
        safety_limits_.joint_timeout_s = joint_timeout_s_;
        safety_limits_.arm_blend_time_s = this->declare_parameter<double>("safety.arm_blend_time_s", 1.5);
        safety_limits_.max_position_step_rad = this->declare_parameter<double>("safety.max_position_step_rad", 0.005);
        safety_limits_.max_velocity_rad_s = this->declare_parameter<double>("safety.max_velocity_rad_s", 0.2);
        safety_limits_.max_acceleration_rad_s2 = this->declare_parameter<double>("safety.max_acceleration_rad_s2", 0.5);
        safety_limits_.max_raw_command_jump_rad = this->declare_parameter<double>("safety.max_raw_command_jump_rad", 0.35);
        disable_jump_check_ = this->declare_parameter<bool>(
            "safety.disable_jump_check",
            false);
        safety_filter_.set_limits(safety_limits_);
        RCLCPP_INFO(
            this->get_logger(),
            "[%s Safety Config] input_timeout_s=%.3f joint_timeout_s=%.3f arm_blend_time_s=%.3f "
            "max_raw_command_jump_rad=%.4f max_position_step_rad=%.4f "
            "max_velocity_rad_s=%.3f max_acceleration_rad_s2=%.3f",
            arm_side_.c_str(),
            safety_limits_.input_timeout_s,
            safety_limits_.joint_timeout_s,
            safety_limits_.arm_blend_time_s,
            safety_limits_.max_raw_command_jump_rad,
            safety_limits_.max_position_step_rad,
            safety_limits_.max_velocity_rad_s,
            safety_limits_.max_acceleration_rad_s2);
        RCLCPP_INFO(this->get_logger(),
            "[%s Safety] disable_jump_check=%s",
            arm_side_.c_str(),
            disable_jump_check_ ? "true (motor PD mode)" : "false (active)");

        joint_names_ = this->declare_parameter<std::vector<std::string>>(
            "joint_names",
            default_joint_names());
        joint_to_lock_list_ = this->declare_parameter<std::vector<std::string>>(
            "joint_to_lock_list",
            default_locked_joints());

        std::string pkg_path = ament_index_cpp::get_package_share_directory("openarm_description");
        std::string urdf_file_name = resolve_openarm_urdf(pkg_path);
        std::vector<std::string> pkg_dir{pkg_path};

        RCLCPP_INFO(this->get_logger(), "Using OpenArm URDF: %s", urdf_file_name.c_str());

        robot_ = std::make_shared<rci_robot::OpenArmWrapper>(
            urdf_file_name,
            pkg_dir,
            joint_to_lock_list_);
        nq_ = robot_->nq(true);
        nv_ = robot_->nv(true);

        if (static_cast<int>(joint_names_.size()) != nq_)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "joint_names size (%zu) does not match reduced model nq (%d). Using defaults.",
                joint_names_.size(),
                nq_);
            joint_names_ = default_joint_names();
        }

        ctrl_ = std::make_shared<rci_controller::OpenArmController>(
            this->get_clock(),
            robot_,
            true,
            eef_name_);

        if (command_output_ == "trajectory")
        {
            trajectory_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
                trajectory_topic_,
                10);
        }
        else
        {
            position_command_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
                position_command_topic_,
                10);
        }
        safety_state_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/rci_teleop/" + arm_side_ + "/safety_state",
            10);
        oMi_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/rci_teleop_real/" + arm_side_ + "/eef_pose",
            10);
        target_publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/rci_teleop_real/" + arm_side_ + "/target_pose",
            10);

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            joint_state_topic_,
            10,
            std::bind(&OpenArmReal::joint_state_callback, this, std::placeholders::_1));
        inv3_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            input_topic_,
            10,
            std::bind(&OpenArmReal::inv3_pose_callback, this, std::placeholders::_1));
        enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/rci_teleop/enable",
            10,
            std::bind(&OpenArmReal::enable_callback, this, std::placeholders::_1));
        reset_fault_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/rci_teleop/reset_fault",
            10,
            std::bind(&OpenArmReal::reset_fault_callback, this, std::placeholders::_1));
        const std::string gripper_topic =
            "/" + arm_side_ + "_gripper_controller/joint_trajectory";
        gripper_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            gripper_topic,
            10);
        gripper_cmd_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/rci_inverse3/" + arm_side_ + "/gripper_command",
            10,
            std::bind(&OpenArmReal::gripper_cmd_callback, this, std::placeholders::_1));

        initialize();

        const int period_ms = this->declare_parameter<int>("control_period_ms", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(period_ms),
            std::bind(&OpenArmReal::ctrl_timer, this));

        RCLCPP_INFO(
            this->get_logger(),
            "Real teleop node ready for %s arm. command_output=%s trajectory_topic=%s position_command_topic=%s. Publish std_msgs/Bool true to /rci_teleop/enable to arm.",
            arm_side_.c_str(),
            command_output_.c_str(),
            trajectory_topic_.c_str(),
            position_command_topic_.c_str());
    }

    void OpenArmReal::initialize()
    {
        q_.setZero(nq_);
        v_.setZero(nv_);
        target_ = pinocchio::SE3::Identity();
        target_abs_ = pinocchio::SE3::Identity();
        init_target_ = pinocchio::SE3::Identity();
        init_oMi_ = pinocchio::SE3::Identity();
        oMi_ = pinocchio::SE3::Identity();
    }

    void OpenArmReal::ctrl_timer()
    {
        const rclcpp::Time now = this->now();
        const bool input_ok = input_recent(now);
        if (!input_ok || !teleop_enabled_ || !robot_pose_captured_)
        {
            run_control_step(now);
        }
    }

    void OpenArmReal::run_control_step(const rclcpp::Time & now)
    {
        if (!joint_callback_ok_)
        {
            rci_safety::SafetyOutput output;
            output.mode = rci_safety::SafetyMode::DISABLED;
            output.reason = "waiting for joint state";
            publish_safety_state(output);
            return;
        }

        const auto _t0 = std::chrono::steady_clock::now();

        ctrl_->update_controller(q_, v_);
        const auto _t1 = std::chrono::steady_clock::now();
        auto oMi_list = ctrl_->get_dual_oMi();
        if (oMi_list.empty())
        {
            rci_safety::SafetyOutput output;
            output.mode = rci_safety::SafetyMode::DISABLED;
            output.reason = "waiting for eef pose";
            publish_safety_state(output);
            return;
        }
        oMi_ = oMi_list[0];
        const auto _t2 = std::chrono::steady_clock::now();

        if (!robot_pose_captured_)
        {
            init_oMi_ = oMi_;
            robot_pose_captured_ = true;
            safety_filter_.reset(q_);
            RCLCPP_INFO(this->get_logger(), "%s arm initial pose captured.", arm_side_.c_str());
        }

        const bool input_ok = input_recent(now);
        const bool joint_ok = joint_state_recent(now);
        if (teleop_enabled_ && input_ok &&
            (reanchor_requested_ ||
             last_safety_mode_ == rci_safety::SafetyMode::DISABLED ||
             last_safety_mode_ == rci_safety::SafetyMode::HOLD ||
             last_safety_mode_ == rci_safety::SafetyMode::FAULT))
        {
            reanchor_inputs();
            safety_filter_.reset(q_);
            reanchor_requested_ = false;
        }

        pinocchio::SE3 final_target = init_oMi_;

        if (inv3_ok_)
        {
            final_target = target_;
            final_target.translation() += init_oMi_.translation();
            final_target.rotation() = init_oMi_.rotation() * final_target.rotation();
        }

        Eigen::VectorXd raw_q = q_;
        bool raw_ok = false;
        std::chrono::steady_clock::time_point _t3;
        bool _has_ik_timing = false;
        if (input_ok && inv3_ok_)
        {
            std::vector<pinocchio::SE3> target_list = {final_target};
            const auto ik_start = std::chrono::steady_clock::now();
            raw_q = flatten_qdes(ctrl_->teleop(target_list));
            const auto ik_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - ik_start).count();
            // RCLCPP_INFO_THROTTLE(
            //     this->get_logger(),
            //     *this->get_clock(),
            //     1000,
            //     "[%s IK] teleop_us=%ld",
            //     arm_side_.c_str(),
            //     ik_us);
            raw_ok = raw_q.size() == q_.size();
            _t3 = std::chrono::steady_clock::now();
            _has_ik_timing = true;
        }

        rci_safety::SafetyInput input;
        input.now = now;
        input.current_q = q_;
        input.raw_q = raw_q;
        input.teleop_enabled = teleop_enabled_;
        input.joint_state_ok = joint_ok;
        input.input_ok = input_ok;
        input.raw_command_ok = raw_ok;
        input.reset_fault = reset_fault_requested_;

        // Runtime override: disable raw jump check when motor PD handles torque safety.
        this->get_parameter("safety.disable_jump_check", disable_jump_check_);
        auto active_limits = safety_limits_;
        if (disable_jump_check_)
        {
            active_limits.max_raw_command_jump_rad = 1.0e9;
        }
        safety_filter_.set_limits(active_limits);

        auto output = safety_filter_.update(input);
        const auto _t4 = std::chrono::steady_clock::now();
        reset_fault_requested_ = false;

        if (output.allow_publish && output.command_q.size() == q_.size())
        {
            publish_command(output.command_q);
        }

        publish_tracking(final_target);
        const auto _t5 = std::chrono::steady_clock::now();

        if (_has_ik_timing)
        {
            auto _us = [](auto a, auto b) {
                return std::chrono::duration_cast<std::chrono::microseconds>(b - a).count();
            };
            const long _total_us = _us(_t0, _t5);
            if (_total_us > 5000) {
                RCLCPP_WARN(this->get_logger(),
                    "[%s SLOW] total=%ldus | fk=%ldus | oMi=%ldus"
                    " | ik=%ldus | safety=%ldus | publish=%ldus",
                    arm_side_.c_str(),
                    _total_us,
                    _us(_t0, _t1),
                    _us(_t1, _t2),
                    _us(_t2, _t3),
                    _us(_t3, _t4),
                    _us(_t4, _t5));
            }
        }
        publish_safety_state(output);

        if (last_safety_mode_ == rci_safety::SafetyMode::TELEOP &&
            output.mode != rci_safety::SafetyMode::TELEOP)
        {
            reanchor_requested_ = true;
        }
        last_safety_mode_ = output.mode;
    }

    void OpenArmReal::joint_state_callback(sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (msg->name.empty() || msg->position.empty())
        {
            return;
        }

        Eigen::VectorXd q_next(nq_);
        Eigen::VectorXd v_next(nv_);
        q_next.setZero();
        v_next.setZero();

        for (int i = 0; i < nq_; ++i)
        {
            auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
            if (it == msg->name.end())
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "Joint state missing required joint: %s",
                    joint_names_[i].c_str());
                return;
            }

            const size_t msg_index = std::distance(msg->name.begin(), it);
            if (msg_index >= msg->position.size())
            {
                return;
            }

            q_next(i) = msg->position[msg_index];
            if (msg_index < msg->velocity.size())
            {
                v_next(i) = msg->velocity[msg_index];
            }
        }

        q_ = q_next;
        v_ = v_next;
        joint_callback_ok_ = true;
        last_joint_state_time_ = this->now();
    }

    void OpenArmReal::inv3_pose_callback(geometry_msgs::msg::Pose::SharedPtr msg)
    {
        target_abs_ = pose_msg_to_target(*msg);
        has_abs_ = true;
        last_input_time_ = this->now();

        if (!inv3_ok_)
        {
            init_target_ = target_abs_;
            inv3_ok_ = true;
            log_input_pose(*msg, true);
            return;
        }

        target_ = target_abs_;
        target_.translation() -= init_target_.translation();
        target_.translation()(2) *= 1.5;

        Eigen::Matrix3d handle_calibration = Eigen::Matrix3d::Zero();
        handle_calibration(0, 2) = 1.0;
        handle_calibration(1, 0) = 1.0;
        handle_calibration(2, 1) = 1.0;
        target_.rotation() = handle_calibration * target_.rotation() * handle_calibration.transpose();
        log_input_pose(*msg, false);

        if (joint_callback_ok_ && robot_pose_captured_ && teleop_enabled_) {
            run_control_step(this->now());
        }
    }

    void OpenArmReal::enable_callback(std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data && !teleop_enabled_)
        {
            reanchor_requested_ = true;
        }
        teleop_enabled_ = msg->data;
    }

    void OpenArmReal::reset_fault_callback(std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data)
        {
            reset_fault_requested_ = true;
            reanchor_requested_ = true;
        }
    }

    void OpenArmReal::gripper_cmd_callback(std_msgs::msg::Bool::SharedPtr msg)
    {
        const double position = msg->data ? gripper_open_position_m_ : gripper_close_position_m_;
        const std::string finger_joint =
            "openarm_" + arm_side_ + "_finger_joint1";

        trajectory_msgs::msg::JointTrajectory traj;
        traj.header.stamp = this->now();
        traj.joint_names = {finger_joint};

        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = {position};
        point.velocities = {0.0};
        const auto total_nanoseconds =
            static_cast<int64_t>(std::llround(gripper_move_duration_s_ * 1e9));
        point.time_from_start.sec = static_cast<int32_t>(total_nanoseconds / 1000000000);
        point.time_from_start.nanosec =
            static_cast<uint32_t>(total_nanoseconds % 1000000000);

        traj.points.push_back(point);
        gripper_pub_->publish(traj);

        RCLCPP_INFO(this->get_logger(),
            "[%s Gripper] %s → joint=%.4f m",
            arm_side_.c_str(),
            msg->data ? "OPEN" : "CLOSE",
            position);
    }

    void OpenArmReal::reanchor_inputs()
    {
        if (has_abs_)
        {
            init_target_ = target_abs_;
            target_ = pinocchio::SE3::Identity();
            inv3_ok_ = true;
        }

        init_oMi_ = oMi_;
        RCLCPP_INFO(this->get_logger(), "%s arm teleop input re-anchored.", arm_side_.c_str());
    }

    void OpenArmReal::publish_command(const Eigen::VectorXd & command_q)
    {
        if (command_output_ == "forward_position")
        {
            publish_position_command(command_q);
            return;
        }

        publish_trajectory(command_q);
    }

    void OpenArmReal::publish_trajectory(const Eigen::VectorXd & command_q)
    {
        if (!trajectory_pub_)
        {
            return;
        }

        trajectory_msgs::msg::JointTrajectory msg;
        msg.header.stamp = this->now();
        msg.joint_names = joint_names_;

        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions.resize(command_q.size());
        for (int i = 0; i < command_q.size(); ++i)
        {
            point.positions[i] = command_q(i);
        }
        const int32_t duration_sec = static_cast<int32_t>(trajectory_point_time_s_);
        const double fractional_sec = trajectory_point_time_s_ - static_cast<double>(duration_sec);
        point.time_from_start.sec = duration_sec;
        point.time_from_start.nanosec = static_cast<uint32_t>(fractional_sec * 1e9);
        msg.points.push_back(point);

        if (debug_log_trajectory_)
        {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                debug_log_period_ms_,
                "%s trajectory command topic=%s time_from_start=%.3f q=[%s]",
                arm_side_.c_str(),
                trajectory_topic_.c_str(),
                trajectory_point_time_s_,
                format_vector(command_q).c_str());
        }

        trajectory_pub_->publish(msg);
    }

    void OpenArmReal::publish_position_command(const Eigen::VectorXd & command_q)
    {
        if (!position_command_pub_)
        {
            return;
        }

        std_msgs::msg::Float64MultiArray msg;
        msg.data.resize(command_q.size());
        for (int i = 0; i < command_q.size(); ++i)
        {
            msg.data[i] = command_q(i);
        }

        if (debug_log_trajectory_)
        {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                debug_log_period_ms_,
                "%s forward position command topic=%s q=[%s]",
                arm_side_.c_str(),
                position_command_topic_.c_str(),
                format_vector(command_q).c_str());
        }

        position_command_pub_->publish(msg);
    }

    void OpenArmReal::log_input_pose(const geometry_msgs::msg::Pose & msg, bool initial_sample)
    {
        if (!debug_log_input_pose_)
        {
            return;
        }

        const auto & relative_translation = target_.translation();
        const auto & absolute_translation = target_abs_.translation();
        const Eigen::VectorXd relative_log6 = pinocchio::log6(target_).toVector();
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            debug_log_period_ms_,
            "%s tip_pose%s raw_pos=[%.6f %.6f %.6f] raw_quat=[%.6f %.6f %.6f %.6f] abs_t=[%.6f %.6f %.6f] rel_t=[%.6f %.6f %.6f] rel_log6=[%s]",
            arm_side_.c_str(),
            initial_sample ? " initial" : "",
            msg.position.x,
            msg.position.y,
            msg.position.z,
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
            absolute_translation(0),
            absolute_translation(1),
            absolute_translation(2),
            relative_translation(0),
            relative_translation(1),
            relative_translation(2),
            format_vector(relative_log6).c_str());
    }

    std::string OpenArmReal::format_vector(const Eigen::VectorXd & value) const
    {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(6);
        for (int i = 0; i < value.size(); ++i)
        {
            if (i > 0)
            {
                stream << ' ';
            }
            stream << value(i);
        }
        return stream.str();
    }

    void OpenArmReal::publish_tracking(const pinocchio::SE3 & target)
    {
        Eigen::VectorXd target_6d = pinocchio::log6(target).toVector();
        Eigen::VectorXd oMi_6d = pinocchio::log6(oMi_).toVector();

        std_msgs::msg::Float64MultiArray msg_target;
        msg_target.data.resize(6);
        std::copy(target_6d.data(), target_6d.data() + 6, msg_target.data.begin());

        std_msgs::msg::Float64MultiArray msg_oMi;
        msg_oMi.data.resize(6);
        std::copy(oMi_6d.data(), oMi_6d.data() + 6, msg_oMi.data.begin());

        target_publisher_->publish(msg_target);
        oMi_publisher_->publish(msg_oMi);
    }

    void OpenArmReal::publish_safety_state(const rci_safety::SafetyOutput & output)
    {
        std_msgs::msg::String msg;
        std::ostringstream ss;
        ss << rci_safety::SafetyFilter::mode_name(output.mode);
        if (!output.reason.empty())
        {
            ss << ": " << output.reason;
        }
        msg.data = ss.str();
        safety_state_pub_->publish(msg);
    }

    Eigen::VectorXd OpenArmReal::flatten_qdes(const std::vector<Eigen::VectorXd> & qdes_list) const
    {
        Eigen::VectorXd result(nq_);
        result.setZero();

        if (qdes_list.empty())
        {
            return result;
        }

        const int nq_arm = (qdes_list.size() == 1) ? nq_ : nq_ / 2;
        result.head(nq_arm) = qdes_list[0].head(nq_arm);

        if (qdes_list.size() == 2)
        {
            result.tail(nq_arm) = qdes_list[1].head(nq_arm);
        }

        return result;
    }

    pinocchio::SE3 OpenArmReal::pose_msg_to_target(const geometry_msgs::msg::Pose & msg) const
    {
        Eigen::Quaterniond quat(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
        quat.normalize();
        Eigen::Vector3d position(msg.position.x, msg.position.y, msg.position.z);
        return pinocchio::SE3(quat.toRotationMatrix(), position);
    }

    bool OpenArmReal::joint_state_recent(const rclcpp::Time & now) const
    {
        return joint_callback_ok_ && (now - last_joint_state_time_).seconds() <= joint_timeout_s_;
    }

    bool OpenArmReal::input_recent(const rclcpp::Time & now) const
    {
        if (!inv3_ok_)
        {
            return false;
        }
        return (now - last_input_time_).seconds() <= input_timeout_s_;
    }

    std::vector<std::string> OpenArmReal::default_joint_names() const
    {
        const std::string prefix = "openarm_" + arm_side_ + "_joint";
        return {
            prefix + "1",
            prefix + "2",
            prefix + "3",
            prefix + "4",
            prefix + "5",
            prefix + "6",
            prefix + "7"
        };
    }

    std::vector<std::string> OpenArmReal::default_locked_joints() const
    {
        const std::string inactive_side = (arm_side_ == "left") ? "right" : "left";
        const std::string inactive_prefix = "openarm_" + inactive_side + "_joint";

        return {
            inactive_prefix + "1",
            inactive_prefix + "2",
            inactive_prefix + "3",
            inactive_prefix + "4",
            inactive_prefix + "5",
            inactive_prefix + "6",
            inactive_prefix + "7",
            "openarm_left_finger_joint1",
            "openarm_left_finger_joint2",
            "openarm_right_finger_joint1",
            "openarm_right_finger_joint2"
        };
    }

    std::string OpenArmReal::default_trajectory_topic() const
    {
        return "/" + arm_side_ + "_joint_trajectory_controller/joint_trajectory";
    }

    std::string OpenArmReal::default_position_command_topic() const
    {
        return "/" + arm_side_ + "_forward_position_controller/commands";
    }
}
