#include "navigation_carla_interface/navigation_carla_interface_node.hpp"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto carla_interface = std::make_shared<CarlaInterfaceNode>();
    rclcpp::spin(carla_interface);
    rclcpp::shutdown();
}