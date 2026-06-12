#include "rci_openarm_controller/real/real.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rci_real::OpenArmReal>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
