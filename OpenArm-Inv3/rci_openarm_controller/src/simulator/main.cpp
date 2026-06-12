#include "rclcpp/rclcpp.hpp"
#include "rci_openarm_controller/simulator/simulator.hpp"


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rci_simulator::OpenArm_Simulator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}