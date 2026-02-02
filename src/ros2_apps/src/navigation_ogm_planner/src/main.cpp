#include "navigation_ogm_planner/navigation_ogm_planner_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationOGMPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}