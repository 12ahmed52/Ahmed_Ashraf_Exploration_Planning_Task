#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class OccupancyGridGenerationNode : public rclcpp::Node
{
   public:
    OccupancyGridGenerationNode();

   private:
    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void point_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void publish_occupancy_grid();

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_point_cloud_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometry_sub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr m_occupancy_pub;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    grid_map::GridMap m_grid_map;

    float m_log_odds_occ;
    float m_log_odds_free;
    float m_min_log_odds;
    float m_max_log_odds;

    float m_vehicle_x{};
    float m_vehicle_y{};
};
