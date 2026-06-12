#include "inverse3/ros2_inverse_bridge/timing.hpp"

#include <gtest/gtest.h>

TEST(BridgeTiming, ConvertsCommonRatesToMicroseconds)
{
  EXPECT_EQ(inverse3_bridge::period_us_from_publish_rate_hz(100.0), 10000);
  EXPECT_EQ(inverse3_bridge::period_us_from_publish_rate_hz(1000.0), 1000);
}

TEST(BridgeTiming, RoundsFractionalRatesToNearestMicrosecond)
{
  EXPECT_EQ(inverse3_bridge::period_us_from_publish_rate_hz(333.333), 3000);
}

TEST(BridgeTiming, InvalidRatesUseDefaultPeriod)
{
  EXPECT_EQ(
    inverse3_bridge::period_us_from_publish_rate_hz(0.0),
    inverse3_bridge::period_us_from_publish_rate_hz(inverse3_bridge::kDefaultPublishRateHz));
  EXPECT_EQ(
    inverse3_bridge::period_us_from_publish_rate_hz(-1000.0),
    inverse3_bridge::period_us_from_publish_rate_hz(inverse3_bridge::kDefaultPublishRateHz));
}

TEST(BridgeTiming, BuildsChronoPeriodFromRate)
{
  EXPECT_EQ(inverse3_bridge::period_from_publish_rate_hz(1000.0).count(), 1000);
}
