#include "navigation_exploration/navigation_exploration_node.hpp"

using std::placeholders::_1;

NavigationExplorationNode::NavigationExplorationNode() : Node("navigation_exploration_node")
{
    m_explorer = std::make_unique<navigation::exploration::FrontierExploration>();

    navigation::exploration::BoundingBox box;
    box.x_min = -38.87187957763672;
    box.y_min = 9.980871200561523;
    box.x_max = 20.173255920410156;
    box.y_max = 50.10161590576172;

    m_explorer->set_search_area(box);

    m_map_sub = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/ogm", 1, std::bind(&NavigationExplorationNode::map_callback, this, _1));

    m_odom_sub = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/ego_vehicle/odometry", 1,
        std::bind(&NavigationExplorationNode::odom_callback, this, _1));

    m_goal_pub = this->create_publisher<geometry_msgs::msg::PointStamped>("/exploration_goal", 1);

    m_goal_active = false;
    m_goal_tolerance = 4.0;

    RCLCPP_INFO(this->get_logger(), "Ackermann-aware Parking Exploration Node started.");
}

void NavigationExplorationNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;

    m_curr_state.m_pose_x = p.x;
    m_curr_state.m_pose_y = p.y;
    m_curr_state.m_pose_z = p.z;

    m_curr_state.m_euler_orientation.m_yaw =
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

bool NavigationExplorationNode::is_goal_reached() const
{
    double dx = m_curr_state.m_pose_x - m_current_goal.m_x;
    double dy = m_curr_state.m_pose_y - m_current_goal.m_y;
    double dist = std::sqrt(dx * dx + dy * dy);
    return dist < m_goal_tolerance;
}

bool NavigationExplorationNode::is_goal_free(const navigation::interfaces::OGM& ogm) const
{
    const double safe_radius = 1.0;
    const double res = ogm.m_meta_data.m_resolution;

    int goal_x = static_cast<int>((m_current_goal.m_x - ogm.m_meta_data.m_origin.m_x) / res);
    int goal_y = static_cast<int>((m_current_goal.m_y - ogm.m_meta_data.m_origin.m_y) / res);

    int width = ogm.m_meta_data.m_width;
    int height = ogm.m_meta_data.m_height;

    int radius_cells = static_cast<int>(std::ceil(safe_radius / res));

    for (int dy = -radius_cells; dy <= radius_cells; ++dy)
    {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx)
        {
            int nx = goal_x + dx;
            int ny = goal_y + dy;

            if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;

            double dist = std::hypot(dx * res, dy * res);
            if (dist > safe_radius) continue;

            int idx = ny * width + nx;
            if (ogm.m_data[idx] >= 50 && ogm.m_data[idx] != 255)
            {
                return false;
            }
        }
    }

    return true;
}

void NavigationExplorationNode::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    navigation::interfaces::OGM ogm;
    ogm.m_meta_data.m_resolution = msg->info.resolution;
    ogm.m_meta_data.m_width = msg->info.width;
    ogm.m_meta_data.m_height = msg->info.height;

    ogm.m_meta_data.m_origin.m_x = msg->info.origin.position.x;
    ogm.m_meta_data.m_origin.m_y = msg->info.origin.position.y;
    ogm.m_meta_data.m_origin.m_z = msg->info.origin.position.z;

    ogm.m_meta_data.m_origin.m_quat_orientation.m_x = msg->info.origin.orientation.x;
    ogm.m_meta_data.m_origin.m_quat_orientation.m_y = msg->info.origin.orientation.y;
    ogm.m_meta_data.m_origin.m_quat_orientation.m_z = msg->info.origin.orientation.z;
    ogm.m_meta_data.m_origin.m_quat_orientation.m_w = msg->info.origin.orientation.w;

    ogm.m_data = std::vector<unsigned char>(msg->data.begin(), msg->data.end());

    m_explorer->set_ogm(ogm);
    m_explorer->set_vehicle_state(m_curr_state);

    if (!m_goal_active || is_goal_reached() || !is_goal_free(ogm))
    {
        navigation::interfaces::Pose goal_pose = m_explorer->compute_exploration_goal();

        if (goal_pose.m_x != 0.0 || goal_pose.m_y != 0.0)
        {
            geometry_msgs::msg::PointStamped goal_msg;
            goal_msg.header.stamp = this->now();
            goal_msg.header.frame_id = "map";
            goal_msg.point.x = goal_pose.m_x;
            goal_msg.point.y = goal_pose.m_y;
            goal_msg.point.z = m_curr_state.m_pose_z;

            m_goal_pub->publish(goal_msg);

            m_current_goal = goal_pose;
            m_goal_active = true;

            RCLCPP_INFO(this->get_logger(), "Exploration goal published: (%.2f, %.2f)",
                        goal_pose.m_x, goal_pose.m_y);
        }
    }
}
