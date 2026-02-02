#include <rclcpp/rclcpp.hpp>

#include "navigation_exploration/navigation_exploration_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NavigationExplorationNode>());
    rclcpp::shutdown();
    return 0;
}
