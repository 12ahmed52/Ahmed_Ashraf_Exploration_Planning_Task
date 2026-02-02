#pragma once

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "navigation_interfaces/navigation_interfaces.hpp"
#include "navigation_lateral_controller/adaptive_pure_pursuit.hpp"
#include "navigation_lateral_controller/pure_pursuit.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2/LinearMath/Quaternion.h"

class NavigationTrajectoryFollowerNode : public rclcpp::Node
{
   public:
    NavigationTrajectoryFollowerNode();

   private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometry_subscriber;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr m_trajectory_subscriber;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDrive>::SharedPtr m_control_publisher;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr m_look_ahead_point_pub;

    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void trajectory_callback(const std_msgs::msg::ByteMultiArray::SharedPtr msg);
    void control_timer_callback();

    std::vector<navigation::interfaces::Trajectory> split_trajectory_by_direction(
        const navigation::interfaces::Trajectory& full_traj);

    std::unique_ptr<navigation::lateral_controller::AdaptivePurePursuit> m_lateral_controller;

    navigation::interfaces::VehicleState m_current_vehicle_state;
    navigation::interfaces::VehicleInfo m_vehicle_info;
    navigation::interfaces::ControlCommands m_control_commands;

    rclcpp::TimerBase::SharedPtr m_control_timer;

    bool m_trajectory_recieved{false};
    bool m_goal_rached{false};
    std::vector<navigation::interfaces::Trajectory> m_segments;
    size_t m_current_segment_index{0};
    bool m_segment_active{false};
};