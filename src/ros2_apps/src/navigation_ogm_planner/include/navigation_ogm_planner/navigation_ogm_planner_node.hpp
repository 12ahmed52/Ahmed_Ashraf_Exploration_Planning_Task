#pragma once

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>

#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "navigation_interfaces/navigation_interfaces.hpp"
#include "navigation_ogm_planners/hybrid_a_star.hpp"
#include "navigation_velocity_profile/s_curve_velocity_profile.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"

class NavigationOGMPlannerNode : public rclcpp::Node
{
   public:
    NavigationOGMPlannerNode();

   private:
    void ogm_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    nav_msgs::msg::Path trajectory_to_path_msg(const navigation::interfaces::Trajectory &traj,
                                               const std::string &frame_id = "map");

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr m_ogm_subscriber;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_subscriber;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr m_goal_subscriber;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_publisher;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr m_serialized_path_publisher;

    std::unique_ptr<navigation::ogm_planners::HybridAStar> m_hybrid_a_star;
    std::unique_ptr<navigation::velocity_generation::SCurveVelocityPlanner>
        m_velocity_profile_generator;

    double m_initial_yaw{0};
};