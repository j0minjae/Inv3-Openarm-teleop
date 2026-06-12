#include "rci_openarm_controller/real/real.hpp"

#include <stdexcept>

#include <gtest/gtest.h>

TEST(OpenArmRealNodeTest, ValidatesArmSideWithoutStartingRosGraph)
{
    EXPECT_NO_THROW(rci_real::validate_arm_side("left"));
    EXPECT_NO_THROW(rci_real::validate_arm_side("right"));
    EXPECT_THROW(rci_real::validate_arm_side("center"), std::invalid_argument);
}
