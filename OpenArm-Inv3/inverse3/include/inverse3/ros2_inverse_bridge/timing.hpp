#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>

namespace inverse3_bridge
{
constexpr double kDefaultPublishRateHz = 100.0;
constexpr int64_t kMinPublishPeriodUs = 1;

inline int64_t period_us_from_publish_rate_hz(double publish_rate_hz)
{
  double rate = publish_rate_hz;
  if (!std::isfinite(rate) || rate <= 0.0)
  {
    rate = kDefaultPublishRateHz;
  }

  const auto period_us = static_cast<int64_t>(std::llround(1000000.0 / rate));
  return period_us < kMinPublishPeriodUs ? kMinPublishPeriodUs : period_us;
}

inline std::chrono::microseconds period_from_publish_rate_hz(double publish_rate_hz)
{
  return std::chrono::microseconds(period_us_from_publish_rate_hz(publish_rate_hz));
}
}  // namespace inverse3_bridge
