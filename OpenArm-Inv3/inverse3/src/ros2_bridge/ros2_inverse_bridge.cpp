#include "inverse3/ros2_inverse_bridge/ros2_inverse_bridge.hpp"

#include <sstream>

namespace
{
std::string uuid_to_string(API::UUID& uuid)
{
    std::ostringstream os;
    uuid.Print(os);
    return os.str();
}
}

namespace inverse3_bridge
{
void LatencyTracker::print_report(const rclcpp::Logger& logger, std::chrono::microseconds expected_period)
{
    auto print_full = [&](const char* label, const LatencyStatBuffer& buf)
    {
        const auto stats = buf.compute_stats(scratch.data());
        RCLCPP_INFO(
            logger,
            "[%s]  mean=%.1fus  std=%.1fus  p95=%ldus  p99=%ldus  min=%ldus  max=%ldus",
            label,
            stats.mean_us,
            stats.stddev_us,
            static_cast<long>(stats.p95_us),
            static_cast<long>(stats.p99_us),
            static_cast<long>(stats.min_us),
            static_cast<long>(stats.max_us));
    };

    auto print_total = [&](const char* label, const LatencyStatBuffer& buf)
    {
        const auto stats = buf.compute_stats(scratch.data());
        RCLCPP_INFO(
            logger,
            "[%s]  mean=%.1fus  std=%.1fus  p95=%ldus  p99=%ldus",
            label,
            stats.mean_us,
            stats.stddev_us,
            static_cast<long>(stats.p95_us),
            static_cast<long>(stats.p99_us));
    };

    // RCLCPP_INFO(logger, "=== Serial Blocking Latency Report (10s window) ===");
    // print_full("Left  Inv3 EndEffectorForce   ", left_inv3_us);
    // print_full("Left  Grip GetVersegripStatus ", left_grip_us);
    // print_full("Right Inv3 EndEffectorForce   ", right_inv3_us);
    // print_full("Right Grip GetVersegripStatus ", right_grip_us);
    // print_total("Left  publish_arm total       ", left_total_us);
    // print_total("Right publish_arm total       ", right_total_us);
    // print_total("pub_timer total               ", timer_total_us);

    // const auto interval_stats = timer_interval_us.compute_stats(scratch.data());
    // RCLCPP_INFO(
    //     logger,
    //     "[Timer interval jitter         ]  mean=%.1fus expected=%ldus  p99=%ldus  max=%ldus",
    //     interval_stats.mean_us,
    //     static_cast<long>(expected_period.count()),
    //     static_cast<long>(interval_stats.p99_us),
    //     static_cast<long>(interval_stats.max_us));
    // RCLCPP_INFO(logger, "===================================================");

    reset_all();
}
}  // namespace inverse3_bridge

Inverse3Bridge::Inverse3Bridge()
: Node("inverse3_bridge")
{
    publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz",inverse3_bridge::kDefaultPublishRateHz);
    publish_period_ = inverse3_bridge::period_from_publish_rate_hz(publish_rate_hz_);
    debug_log_timing_ = this->declare_parameter<bool>("debug.log_timing", false);
    timing_log_period_ms_ = this->declare_parameter<int>("debug.timing_log_period_ms", 1000);
    overrun_log_period_ms_ = this->declare_parameter<int>("debug.overrun_log_period_ms", 1000);

    // Expected per-call budget = publish_period / 4 (two arms x two serial calls).
    per_call_budget_ = publish_period_ / 4;
    per_call_overrun_threshold_ = per_call_budget_ * 2;

    timer_ = this->create_wall_timer(publish_period_, std::bind(&Inverse3Bridge::pub_timer, this));

    latency_report_timer_ = this->create_wall_timer(
        std::chrono::seconds(10),
        [this]() { latency_tracker_.print_report(this->get_logger(), publish_period_); });

    RCLCPP_INFO(
        this->get_logger(),
        "Inverse3 bridge publish_rate_hz=%.3f period_us=%ld debug.log_timing=%s",
        publish_rate_hz_,
        static_cast<long>(publish_period_.count()),
        debug_log_timing_ ? "true" : "false");

    // 1. ROS Publisher
    publisher_l_ = this->create_publisher<geometry_msgs::msg::Pose>("/rci_inverse3/left/tip_pose", 10);
    publisher_r_ = this->create_publisher<geometry_msgs::msg::Pose>("/rci_inverse3/right/tip_pose", 10);
    gripper_pub_l_ = this->create_publisher<std_msgs::msg::Bool>(
        "/rci_inverse3/left/gripper_command", 10);
    gripper_pub_r_ = this->create_publisher<std_msgs::msg::Bool>(
        "/rci_inverse3/right/gripper_command", 10);
    
    // 2. 고정된 포트 이름 사용
    inverse3_port_name_l_ = "/dev/inverse3_left";
    inverse3_port_name_r_ = "/dev/inverse3_right";
    // Versegrip
    handle_port_name_l_ = "/dev/versegrip_left";
    handle_port_name_r_ = "/dev/versegrip_right";

    // ---------------------------------------------------------
    // 1. 왼팔 연결 시도
    // ---------------------------------------------------------
    RCLCPP_INFO(this->get_logger(), "=== Initializing Left Arm ===");
    bool inv3_l_ok = connect_device("Left Inverse3", inverse3_port_name_l_, inverse3_stream_l_, inverse3_device_l_);
    bool grip_l_ok = connect_device("Left Handle", handle_port_name_l_, handle_stream_l_, handle_device_l_);

    if (inv3_l_ok && grip_l_ok) {
        // 장치가 잘 열렸으면 Wakeup 시도
        // (Wakeup도 실패할 수 있으므로 예외처리 필요)
        try {
            auto device_info = inverse3_device_l_->DeviceWakeup();
            RCLCPP_INFO(
                this->get_logger(),
                "Left Inverse3 DeviceWakeup info: device_id=%u model=%u hw=%u fw=%u uuid=%s",
                static_cast<unsigned int>(device_info.device_id),
                static_cast<unsigned int>(device_info.device_model_number),
                static_cast<unsigned int>(device_info.hardware_version),
                static_cast<unsigned int>(device_info.firmware_version),
                uuid_to_string(device_info.device_id_ext).c_str());

            try {
                auto firmware_ext = inverse3_device_l_->FirmwareVersionExtQuery();
                RCLCPP_INFO(
                    this->get_logger(),
                    "Left Inverse3 FirmwareVersionExt: firmware_uuid=%s",
                    uuid_to_string(firmware_ext.firmware_version_id).c_str());
            } catch (const std::exception& e) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Left Inverse3 FirmwareVersionExtQuery Failed: %s",
                    e.what());
            }

            left_arm_ready_ = true;
            RCLCPP_INFO(this->get_logger(), "Left Arm is READY.");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Left Arm Wakeup Failed: %s", e.what());
            left_arm_ready_ = false;
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "Left Arm initialization skipped (Device missing).");
    }

    // ---------------------------------------------------------
    // 2. 오른팔 연결 시도
    // ---------------------------------------------------------
    RCLCPP_INFO(this->get_logger(), "=== Initializing Right Arm ===");
    bool inv3_r_ok = connect_device("Right Inverse3", inverse3_port_name_r_, inverse3_stream_r_, inverse3_device_r_);
    bool grip_r_ok = connect_device("Right Handle", handle_port_name_r_, handle_stream_r_, handle_device_r_);

    if (inv3_r_ok && grip_r_ok) {
        try {
            auto device_info = inverse3_device_r_->DeviceWakeup();
            RCLCPP_INFO(
                this->get_logger(),
                "Right Inverse3 DeviceWakeup info: device_id=%u model=%u hw=%u fw=%u uuid=%s",
                static_cast<unsigned int>(device_info.device_id),
                static_cast<unsigned int>(device_info.device_model_number),
                static_cast<unsigned int>(device_info.hardware_version),
                static_cast<unsigned int>(device_info.firmware_version),
                uuid_to_string(device_info.device_id_ext).c_str());

            try {
                auto firmware_ext = inverse3_device_r_->FirmwareVersionExtQuery();
                RCLCPP_INFO(
                    this->get_logger(),
                    "Right Inverse3 FirmwareVersionExt: firmware_uuid=%s",
                    uuid_to_string(firmware_ext.firmware_version_id).c_str());
            } catch (const std::exception& e) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Right Inverse3 FirmwareVersionExtQuery Failed: %s",
                    e.what());
            }

            right_arm_ready_ = true;
            RCLCPP_INFO(this->get_logger(), "Right Arm is READY.");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Right Arm Wakeup Failed: %s", e.what());
            right_arm_ready_ = false;
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "Right Arm initialization skipped (Device missing).");
    }

    if (!left_arm_ready_ && !right_arm_ready_) {
        RCLCPP_ERROR(this->get_logger(), "No devices connected! Shutting down.");
        rclcpp::shutdown();
    }

    inv3_calibration_to_openarm_l_ = Eigen::MatrixXd::Zero(3, 3);
    inv3_calibration_to_openarm_l_(0, 0) = 1;
    inv3_calibration_to_openarm_l_(1, 1) = 1;
    inv3_calibration_to_openarm_l_(2, 2) = 1;

    inv3_calibration_to_openarm_r_ = Eigen::MatrixXd::Zero(3, 3);
    inv3_calibration_to_openarm_r_(0, 0) = 1;
    inv3_calibration_to_openarm_r_(1, 1) = 1;
    inv3_calibration_to_openarm_r_(2, 2) = 1;
}

void Inverse3Bridge::publish_gripper_cmd(bool is_left, bool closed)
{
    std_msgs::msg::Bool msg;
    msg.data = closed;
    (is_left ? gripper_pub_l_ : gripper_pub_r_)->publish(msg);
}

template <typename DeviceType>
bool Inverse3Bridge::connect_device(
    std::string name, 
    std::string port, 
    std::unique_ptr<API::IO::SerialStream>& stream, 
    std::unique_ptr<DeviceType>& device)
{
    // 1. 파일 시스템 존재 확인 (물리적으로 연결되어 있는지)
    if (!std::filesystem::exists(port)) {
        RCLCPP_WARN(this->get_logger(), "[%s] Port not found: %s", name.c_str(), port.c_str());
        return false;
    }

    // 2. 연결 시도 (권한 문제나 이미 사용 중인 경우 대비)
    try {
        stream = std::make_unique<API::IO::SerialStream>(port.c_str());
        device = std::make_unique<DeviceType>(stream.get());
        RCLCPP_INFO(this->get_logger(), "[%s] Connected: %s", name.c_str(), port.c_str());
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "[%s] Connection Error: %s", name.c_str(), e.what());
        return false;
    } catch (...) {
        RCLCPP_ERROR(this->get_logger(), "[%s] Unknown Error during connection", name.c_str());
        return false;
    }
}

std::chrono::microseconds Inverse3Bridge::publish_arm(
    API::Devices::Inverse3* inv3_device,
    API::Devices::Handle* handle_device,
    rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub,
    bool is_left) // <--- 추가된 인자
{
    const auto start_time = std::chrono::steady_clock::now();
    const auto inv3_start_time = std::chrono::steady_clock::now();
    auto state = inv3_device->EndEffectorForce({});
    const auto inv3_end_time = std::chrono::steady_clock::now();
    const auto handle_start_time = std::chrono::steady_clock::now();
    auto data = handle_device->GetVersegripStatus();
    const auto handle_end_time = std::chrono::steady_clock::now();

    // RCLCPP_INFO_THROTTLE(
    //     this->get_logger(),
    //     *this->get_clock(),
    //     1000,
    //     "[%s Handle] status device_id=%u error_flag=%u hall=%u buttons=%u battery=%.3f "
    //     "quat_array_wxyz=[%.6f, %.6f, %.6f, %.6f] quat_struct=[x=%.6f, y=%.6f, z=%.6f, w=%.6f]",
    //     is_left ? "Left" : "Right",
    //     static_cast<unsigned int>(data.device_id),
    //     static_cast<unsigned int>(data.error_flag),
    //     static_cast<unsigned int>(data.hall_effect_sensor_level),
    //     static_cast<unsigned int>(data.buttons),
    //     data.battery_level,
    //     data.quaternion[0],
    //     data.quaternion[1],
    //     data.quaternion[2],
    //     data.quaternion[3],
    //     data.q.x,
    //     data.q.y,
    //     data.q.z,
    //     data.q.w);

    bool& last_btn_edge = is_left ? last_btn_l_ : last_btn_r_;
    bool& gripper_open = is_left ? gripper_open_l_ : gripper_open_r_;

    // Step 1: resolve button state (ignore error_flag=2)
    const bool btn_now_resolved =
        (data.error_flag == 2) ? last_btn_edge : (data.buttons != 0);

    // Step 2: rising edge -> toggle
    if (btn_now_resolved && !last_btn_edge) {
        gripper_open = !gripper_open;
        std_msgs::msg::Bool msg;
        msg.data = gripper_open;
        (is_left ? gripper_pub_l_ : gripper_pub_r_)->publish(msg);
        RCLCPP_INFO(this->get_logger(),
            "[%s Gripper] %s",
            is_left ? "Left" : "Right",
            gripper_open ? "OPEN" : "CLOSE");
    }

    // Step 3: update edge detection state
    last_btn_edge = btn_now_resolved;

    Eigen::Vector3d position(state.position[0], state.position[1], state.position[2]);
    Eigen::Vector3d inv3_wrt_openarm;

    // ---------------------------------------------------------
    // [핵심] is_left 플래그에 따라 다른 계산 적용
    // ---------------------------------------------------------
    if (is_left) {
        // [왼팔 전용 계산]
        inv3_wrt_openarm = inv3_calibration_to_openarm_l_ * position;
    }
    else {
        // [오른팔 전용 계산]
        inv3_wrt_openarm = inv3_calibration_to_openarm_r_ * position;
    }

    // Publish tip Pose
    geometry_msgs::msg::Pose pose_msg;
    pose_msg.position.x = inv3_wrt_openarm[0];
    pose_msg.position.y = inv3_wrt_openarm[1];
    pose_msg.position.z = inv3_wrt_openarm[2];

    if (data.error_flag == 0) {
        // VerseGrip raw quaternion array is WXYZ; ROS geometry_msgs uses XYZW.
        pose_msg.orientation.w = data.quaternion[0];
        pose_msg.orientation.x = data.quaternion[1];
        pose_msg.orientation.y = data.quaternion[2];
        pose_msg.orientation.z = data.quaternion[3];
    } else {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "[%s Handle] invalid status error_flag=%u; publishing identity orientation",
            is_left ? "Left" : "Right",
            static_cast<unsigned int>(data.error_flag));
        pose_msg.orientation.x = 0.0;
        pose_msg.orientation.y = 0.0;
        pose_msg.orientation.z = 0.0;
        pose_msg.orientation.w = 1.0;
    }

    pub->publish(pose_msg);

    const auto end_time = std::chrono::steady_clock::now();
    const auto inv3_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        inv3_end_time - inv3_start_time);
    const auto handle_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        handle_end_time - handle_start_time);
    const auto total_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    if (debug_log_timing_)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            timing_log_period_ms_,
            "[%s Bridge] timing total_us=%ld inv3_us=%ld versegrip_us=%ld period_us=%ld",
            is_left ? "Left" : "Right",
            static_cast<long>(total_duration.count()),
            static_cast<long>(inv3_duration.count()),
            static_cast<long>(handle_duration.count()),
            static_cast<long>(publish_period_.count()));
    }

    // Always-on latency profiling (independent of debug.log_timing).
    if (is_left)
    {
        latency_tracker_.left_inv3_us.record(inv3_duration.count());
        latency_tracker_.left_grip_us.record(handle_duration.count());
    }
    else
    {
        latency_tracker_.right_inv3_us.record(inv3_duration.count());
        latency_tracker_.right_grip_us.record(handle_duration.count());
    }

    if (inv3_duration > per_call_overrun_threshold_)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "[%s Bridge] EndEffectorForce overrun call_us=%ld threshold_us=%ld budget_us=%ld",
            is_left ? "Left" : "Right",
            static_cast<long>(inv3_duration.count()),
            static_cast<long>(per_call_overrun_threshold_.count()),
            static_cast<long>(per_call_budget_.count()));
    }

    if (handle_duration > per_call_overrun_threshold_)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "[%s Bridge] GetVersegripStatus overrun call_us=%ld threshold_us=%ld budget_us=%ld",
            is_left ? "Left" : "Right",
            static_cast<long>(handle_duration.count()),
            static_cast<long>(per_call_overrun_threshold_.count()),
            static_cast<long>(per_call_budget_.count()));
    }

    if (total_duration > publish_period_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            overrun_log_period_ms_,
            "[%s Bridge] publish overrun total_us=%ld period_us=%ld",
            is_left ? "Left" : "Right",
            static_cast<long>(total_duration.count()),
            static_cast<long>(publish_period_.count()));
    }

    return total_duration;
}

void Inverse3Bridge::pub_timer()
{
    const auto callback_start_time = std::chrono::steady_clock::now();
    std::chrono::microseconds timer_interval{0};
    const bool had_last_timer_wall_time = has_last_timer_wall_time_;
    if (has_last_timer_wall_time_) {
        timer_interval = std::chrono::duration_cast<std::chrono::microseconds>(
            callback_start_time - last_timer_wall_time_);
    }
    last_timer_wall_time_ = callback_start_time;
    has_last_timer_wall_time_ = true;

    std::future<std::chrono::microseconds> left_future;
    std::future<std::chrono::microseconds> right_future;

    if (left_arm_ready_) {
        left_future = std::async(std::launch::async, [this]() {
            return publish_arm(
                inverse3_device_l_.get(), handle_device_l_.get(), publisher_l_, true);
        });
    }

    if (right_arm_ready_) {
        right_future = std::async(std::launch::async, [this]() {
            return publish_arm(
                inverse3_device_r_.get(), handle_device_r_.get(), publisher_r_, false);
        });
    }

    std::chrono::microseconds left_duration{0};
    std::chrono::microseconds right_duration{0};

    if (left_arm_ready_) {
        left_duration = left_future.get();
    }
    if (right_arm_ready_) {
        right_duration = right_future.get();
    }

    const auto callback_end_time = std::chrono::steady_clock::now();
    const auto callback_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        callback_end_time - callback_start_time);

    // Always-on latency profiling (independent of debug.log_timing).
    if (left_arm_ready_)
    {
        latency_tracker_.left_total_us.record(left_duration.count());
    }
    if (right_arm_ready_)
    {
        latency_tracker_.right_total_us.record(right_duration.count());
    }
    latency_tracker_.timer_total_us.record(callback_duration.count());
    if (had_last_timer_wall_time)
    {
        latency_tracker_.timer_interval_us.record(timer_interval.count());
    }

    if (debug_log_timing_)
    {
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            timing_log_period_ms_,
            "[Bridge Timer] interval_us=%ld callback_us=%ld left_us=%ld right_us=%ld period_us=%ld",
            static_cast<long>(timer_interval.count()),
            static_cast<long>(callback_duration.count()),
            static_cast<long>(left_duration.count()),
            static_cast<long>(right_duration.count()),
            static_cast<long>(publish_period_.count()));
    }

    if (callback_duration > publish_period_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            overrun_log_period_ms_,
            "[Bridge Timer] callback overrun callback_us=%ld period_us=%ld",
            static_cast<long>(callback_duration.count()),
            static_cast<long>(publish_period_.count()));
    }
}
