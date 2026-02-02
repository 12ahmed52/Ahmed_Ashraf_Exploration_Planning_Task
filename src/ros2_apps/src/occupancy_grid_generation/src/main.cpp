#include "occupancy_grid_generation/occupancy_grid_generation_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OccupancyGridGenerationNode>());
    rclcpp::shutdown();
    return 0;
}