#include "navigation_trajectory_follower/navigation_trajectory_follower_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavigationTrajectoryFollowerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}