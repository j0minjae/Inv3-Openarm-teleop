#pragma once

// ROS2
#include "rclcpp/rclcpp.hpp"

// ROS2 MSGS
#include "geometry_msgs/msg/pose.hpp"
#include "inverse3/ros2_inverse_bridge/timing.hpp"
#include "std_msgs/msg/bool.hpp"

// Inverse3 C++ API
#include "inverse3/HardwareAPI.h"


// Eigen
#include <Eigen/Dense>
#include <Eigen/Geometry>

// Standard C++
#include <string.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <filesystem>

namespace API = Haply::HardwareAPI;

namespace inverse3_bridge
{
// Fixed-capacity ring buffer of microsecond samples with no heap allocation
// in the hot path. Overwrites the oldest sample once full.
class LatencyStatBuffer
{
public:
    static constexpr size_t kCapacity = 10000;

    struct Stats
    {
        size_t n = 0;
        double mean_us = 0.0;
        double stddev_us = 0.0;
        int64_t min_us = 0;
        int64_t max_us = 0;
        int64_t p95_us = 0;
        int64_t p99_us = 0;
    };

    void record(int64_t value_us)
    {
        buffer_[head_] = value_us;
        head_ = (head_ + 1) % kCapacity;
        if (count_ < kCapacity)
        {
            ++count_;
        }
    }

    void reset()
    {
        head_ = 0;
        count_ = 0;
    }

    // `scratch` must point to at least kCapacity int64_t entries. It is used
    // as sort space for the percentile calculation so compute_stats() never
    // allocates.
    Stats compute_stats(int64_t* scratch) const
    {
        Stats stats;
        stats.n = count_;
        if (count_ == 0)
        {
            return stats;
        }

        int64_t sum = 0;
        int64_t min_v = std::numeric_limits<int64_t>::max();
        int64_t max_v = std::numeric_limits<int64_t>::min();
        for (size_t i = 0; i < count_; ++i)
        {
            const int64_t v = buffer_[i];
            sum += v;
            min_v = std::min(min_v, v);
            max_v = std::max(max_v, v);
            scratch[i] = v;
        }
        const double mean = static_cast<double>(sum) / static_cast<double>(count_);

        double sq_sum = 0.0;
        for (size_t i = 0; i < count_; ++i)
        {
            const double diff = static_cast<double>(buffer_[i]) - mean;
            sq_sum += diff * diff;
        }

        std::sort(scratch, scratch + count_);

        stats.mean_us = mean;
        stats.stddev_us = std::sqrt(sq_sum / static_cast<double>(count_));
        stats.min_us = min_v;
        stats.max_us = max_v;
        stats.p95_us = percentile(scratch, count_, 0.95);
        stats.p99_us = percentile(scratch, count_, 0.99);
        return stats;
    }

private:
    static int64_t percentile(const int64_t* sorted, size_t n, double p)
    {
        size_t idx = static_cast<size_t>(std::ceil(p * static_cast<double>(n)));
        idx = (idx == 0) ? 0 : idx - 1;
        if (idx >= n)
        {
            idx = n - 1;
        }
        return sorted[idx];
    }

    std::array<int64_t, kCapacity> buffer_{};
    size_t head_ = 0;
    size_t count_ = 0;
};

// Accumulates all serial-call and timer latency samples used for the
// periodic "Serial Blocking Latency Report" printed every 10 seconds.
struct LatencyTracker
{
    LatencyStatBuffer left_inv3_us;
    LatencyStatBuffer left_grip_us;
    LatencyStatBuffer right_inv3_us;
    LatencyStatBuffer right_grip_us;
    LatencyStatBuffer left_total_us;
    LatencyStatBuffer right_total_us;
    LatencyStatBuffer timer_total_us;
    LatencyStatBuffer timer_interval_us;

    // Shared scratch space for percentile sorting; reused sequentially by
    // print_report() so no per-call allocation is needed.
    std::array<int64_t, LatencyStatBuffer::kCapacity> scratch{};

    void reset_all()
    {
        left_inv3_us.reset();
        left_grip_us.reset();
        right_inv3_us.reset();
        right_grip_us.reset();
        left_total_us.reset();
        right_total_us.reset();
        timer_total_us.reset();
        timer_interval_us.reset();
    }

    void print_report(const rclcpp::Logger& logger, std::chrono::microseconds expected_period);
};
}  // namespace inverse3_bridge

class Inverse3Bridge : public rclcpp::Node {
    public:
        Inverse3Bridge();
        ~Inverse3Bridge() {};

    private:
        // Timer
        void pub_timer();
        rclcpp::TimerBase::SharedPtr timer_;

        // [추가] 장치 연결을 시도하고 성공 여부를 반환하는 헬퍼 함수
        template <typename DeviceType>
        bool connect_device(
            std::string name, 
            std::string port, 
            std::unique_ptr<API::IO::SerialStream>& stream, 
            std::unique_ptr<DeviceType>& device
        );

        // [추가] 각 팔의 활성화 상태 플래그
        bool left_arm_ready_ = false;
        bool right_arm_ready_ = false;

        std::chrono::microseconds publish_arm(
            API::Devices::Inverse3* inv3_device,
            API::Devices::Handle* handle_device,
            rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub,
            bool is_left
        );

        // ROS Publisher
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr publisher_l_; // 왼팔
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr publisher_r_; // 오른팔 (기존 publisher_를 변경)

        // Gripper publishers
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_pub_l_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_pub_r_;

        // Button edge detection state
        bool last_btn_l_{false};
        bool last_btn_r_{false};

        // Gripper toggle state
        bool gripper_open_l_{false};
        bool gripper_open_r_{false};

        // Helper
        void publish_gripper_cmd(bool is_left, bool closed);

        double publish_rate_hz_{inverse3_bridge::kDefaultPublishRateHz};
        std::chrono::microseconds publish_period_{inverse3_bridge::period_from_publish_rate_hz(
            inverse3_bridge::kDefaultPublishRateHz)};
        bool debug_log_timing_{false};
        int timing_log_period_ms_{1000};
        int overrun_log_period_ms_{1000};
        bool has_last_timer_wall_time_{false};
        std::chrono::steady_clock::time_point last_timer_wall_time_{};

        // Always-on serial blocking latency profiler (10s rolling report).
        inverse3_bridge::LatencyTracker latency_tracker_;
        rclcpp::TimerBase::SharedPtr latency_report_timer_;
        // Expected per-call budget = publish_period / 4 (two arms x two serial calls).
        std::chrono::microseconds per_call_budget_{};
        // Single-call overrun threshold = 2x per_call_budget_.
        std::chrono::microseconds per_call_overrun_threshold_{};

        // 시리얼 포트 이름 (고정된 이름 사용)
        std::string inverse3_port_name_l_;
        std::string inverse3_port_name_r_;
        std::string handle_port_name_l_;
        std::string handle_port_name_r_; // Versegrip 포트 이름

        // 장치 스트림 및 객체
        std::unique_ptr<API::IO::SerialStream> inverse3_stream_l_;
        std::unique_ptr<API::Devices::Inverse3> inverse3_device_l_;
        std::unique_ptr<API::IO::SerialStream> inverse3_stream_r_;
        std::unique_ptr<API::Devices::Inverse3> inverse3_device_r_;

        std::unique_ptr<API::IO::SerialStream> handle_stream_l_;
        std::unique_ptr<API::Devices::Handle> handle_device_l_;
        std::unique_ptr<API::IO::SerialStream> handle_stream_r_;
        std::unique_ptr<API::Devices::Handle> handle_device_r_;

        // Inverse3 Calibration
        Eigen::MatrixXd inv3_calibration_to_openarm_l_;
        Eigen::MatrixXd inv3_calibration_to_openarm_r_;
        Eigen::MatrixXd handle_calibration_to_openarm_;
};
