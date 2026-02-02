#include "occupancy_grid_generation/occupancy_grid_generation_node.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

#include <cmath>

OccupancyGridGenerationNode::OccupancyGridGenerationNode()
    : Node("occupancy_grid_generation_node"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
{
    m_point_cloud_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/carla/ego_vehicle/lidar", 1,
        std::bind(&OccupancyGridGenerationNode::point_cloud_callback, this, std::placeholders::_1));

    m_odometry_sub = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/ego_vehicle/odometry", 1,
        std::bind(&OccupancyGridGenerationNode::odometry_callback, this, std::placeholders::_1));

    m_occupancy_pub = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/ogm", 1);

    m_grid_map.setFrameId("map");
    m_grid_map.setGeometry(grid_map::Length(150.0, 150.0), 0.6);
    m_grid_map.add("occupancy");
    m_grid_map["occupancy"].setConstant(NAN);
}

void OccupancyGridGenerationNode::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    m_vehicle_x = msg->pose.pose.position.x;
    m_vehicle_y = msg->pose.pose.position.y;
}

void OccupancyGridGenerationNode::point_cloud_callback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    sensor_msgs::msg::PointCloud2 cloud_transformed;
    try
    {
        tf_buffer_.transform(*msg, cloud_transformed, "map", tf2::durationFromSec(0.1));
    }
    catch (tf2::TransformException& ex)
    {
        RCLCPP_WARN(this->get_logger(), "TF transform failed: %s", ex.what());
        return;
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(cloud_transformed, cloud);

    for (const auto& point : cloud.points)
    {
        grid_map::Position position(point.x, point.y);

        if (!m_grid_map.isInside(position)) continue;

        grid_map::Index index;
        m_grid_map.getIndex(position, index);

        float& cell = m_grid_map.at("occupancy", index);

        const float log_free = -0.4f;
        const float log_occ = 0.85f;
        const float max_log = 5.0f;
        const float min_log = -5.0f;

        if (point.z < 0.3)
        {
            if (std::isnan(cell)) cell = 0.0f;
            cell = std::max(min_log, std::min(max_log, cell + log_free));
        }
        else
        {
            if (std::isnan(cell)) cell = 0.0f;
            cell = std::max(min_log, std::min(max_log, cell + log_occ));
        }
    }

    publish_occupancy_grid();
}

void OccupancyGridGenerationNode::publish_occupancy_grid()
{
    nav_msgs::msg::OccupancyGrid occupancy_msg;

    occupancy_msg.header.stamp = this->now();
    occupancy_msg.header.frame_id = "map";

    const auto& size = m_grid_map.getSize();
    const double resolution = m_grid_map.getResolution();
    const auto& position = m_grid_map.getPosition();

    occupancy_msg.info.resolution = resolution;
    occupancy_msg.info.width = size(0);
    occupancy_msg.info.height = size(1);

    occupancy_msg.info.origin.position.x = position.x() - (size(0) * resolution) / 2.0;
    occupancy_msg.info.origin.position.y = position.y() - (size(1) * resolution) / 2.0;
    occupancy_msg.info.origin.position.z = 0.0;
    occupancy_msg.info.origin.orientation.w = 1.0;

    occupancy_msg.data.resize(size(0) * size(1), -1);

    for (grid_map::GridMapIterator it(m_grid_map); !it.isPastEnd(); ++it)
    {
        const grid_map::Index index(*it);

        int linearIndex = (size(1) - 1 - index(1)) * size(0) + (size(0) - 1 - index(0));

        float logodds = m_grid_map.at("occupancy", index);

        if (std::isnan(logodds))
        {
            occupancy_msg.data[linearIndex] = -1;
        }
        else
        {
            float prob = 1.0f - 1.0f / (1.0f + std::exp(logodds));
            if (prob >= 0.65f)
                occupancy_msg.data[linearIndex] = 100;
            else if (prob <= 0.35f)
                occupancy_msg.data[linearIndex] = 0;
            else
                occupancy_msg.data[linearIndex] = -1;
        }
    }

    m_occupancy_pub->publish(occupancy_msg);
}
