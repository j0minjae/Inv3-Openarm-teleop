#include "rclcpp/rclcpp.hpp"
#include "inverse3/ros2_inverse_bridge/ros2_inverse_bridge.hpp"


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Inverse3Bridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}