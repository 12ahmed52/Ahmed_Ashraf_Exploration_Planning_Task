#pragma once

#include <chrono>
#include <fstream>

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "carla_msgs/msg/carla_ego_vehicle_control.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "navigation_longitudinal_controller/pid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

#define max_steering_angle 1.221730351448059

class CarlaInterfaceNode : public rclcpp::Node
{
   public:
    CarlaInterfaceNode();

   private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_carla_odometry_subscriper;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDrive>::SharedPtr m_control_subscriber;

    rclcpp::Publisher<carla_msgs::msg::CarlaEgoVehicleControl>::SharedPtr m_carla_control_publisher;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr m_target_velocity_pub;

    void control_callback(const ackermann_msgs::msg::AckermannDrive::SharedPtr msg);
    void carla_odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    std::unique_ptr<navigation::longitudinal_controller::PID> m_longitudinal_controller;

    double m_target_velocity{};
    nav_msgs::msg::Odometry m_current_odometry;
};