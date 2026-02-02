#pragma once

#include <cmath>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "navigation_exploration/navigation_exploration.hpp"
#include "navigation_interfaces/navigation_interfaces.hpp"

class NavigationExplorationNode : public rclcpp::Node
{
   public:
    NavigationExplorationNode();

   private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    bool is_goal_reached() const;
    bool is_goal_free(const navigation::interfaces::OGM &ogm) const;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr m_map_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr m_goal_pub;

    std::unique_ptr<navigation::exploration::FrontierExploration> m_explorer;

    navigation::interfaces::VehicleState m_curr_state;

    bool m_goal_active;
    navigation::interfaces::Pose m_current_goal;
    double m_goal_tolerance;
};
