#include "navigation_trajectory_follower/navigation_trajectory_follower_node.hpp"

NavigationTrajectoryFollowerNode::NavigationTrajectoryFollowerNode()
    : Node("navigation_trajectory_follower_node")
{
    m_odometry_subscriber = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/ego_vehicle/odometry", 1,
        std::bind(&NavigationTrajectoryFollowerNode::odometry_callback, this,
                  std::placeholders::_1));

    m_trajectory_subscriber = this->create_subscription<std_msgs::msg::ByteMultiArray>(
        "/navigation/local_serialized_path", 1,
        std::bind(&NavigationTrajectoryFollowerNode::trajectory_callback, this,
                  std::placeholders::_1));

    m_control_publisher = this->create_publisher<ackermann_msgs::msg::AckermannDrive>(
        "/navigation/control_command", 1);

    m_lateral_controller = std::make_unique<navigation::lateral_controller::AdaptivePurePursuit>();

    m_look_ahead_point_pub =
        this->create_publisher<geometry_msgs::msg::PoseStamped>("/navigation/look_ahead_point", 1);

    m_vehicle_info.m_lr = 2.0;
    m_vehicle_info.m_lf = 2.0;
    m_vehicle_info.m_vehicle_width = 2.0;
    m_vehicle_info.m_max_steering_angle = 1.22 / 2;
    m_vehicle_info.m_max_steering_rate = 2.5;

    m_lateral_controller->set_vehicle_info(m_vehicle_info);

    m_control_timer = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&NavigationTrajectoryFollowerNode::control_timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Navigation Trajectory Follower Node has been initialized.");
}

void NavigationTrajectoryFollowerNode::odometry_callback(
    const nav_msgs::msg::Odometry::SharedPtr msg)
{
    m_current_vehicle_state.m_pose_x = msg->pose.pose.position.x;
    m_current_vehicle_state.m_pose_y = msg->pose.pose.position.y;
    m_current_vehicle_state.m_velocity = msg->twist.twist.linear.x;

    tf2::Quaternion tf_quat;
    tf2::fromMsg(msg->pose.pose.orientation, tf_quat);

    m_current_vehicle_state.m_euler_orientation.m_yaw = tf2::getYaw(tf_quat);
}

void NavigationTrajectoryFollowerNode::trajectory_callback(
    const std_msgs::msg::ByteMultiArray::SharedPtr msg)
{
    navigation::interfaces::Trajectory trajectory;
    trajectory.deserialize(msg->data);

    m_segments = split_trajectory_by_direction(trajectory);

    if (m_segments.empty()) return;

    m_current_segment_index = 0;
    m_lateral_controller->set_trajectory(m_segments[0]);

    m_segment_active = true;
    m_trajectory_recieved = true;
    m_goal_rached = false;

    RCLCPP_INFO(this->get_logger(), "Trajectory split into %zu segments.", m_segments.size());
}

void NavigationTrajectoryFollowerNode::control_timer_callback()
{
    if (m_goal_rached) return;

    if (!m_trajectory_recieved)
    {
        return;
    }

    m_lateral_controller->set_vehicle_state(m_current_vehicle_state);
    m_lateral_controller->solve(m_control_commands);

    ackermann_msgs::msg::AckermannDrive control_msg;
    control_msg.steering_angle = m_control_commands.m_lateral_commands.m_steering_angle;
    m_current_vehicle_state.m_current_steering_angle = control_msg.steering_angle;

    if (m_lateral_controller->is_goal_reached(0.3))
    {
        RCLCPP_INFO(this->get_logger(), "Segment %zu finished", m_current_segment_index);

        m_current_segment_index++;

        if (m_current_segment_index >= m_segments.size())
        {
            RCLCPP_INFO(this->get_logger(), "Final Goal Reached!");
            control_msg.speed = 0.0;
            control_msg.steering_angle = 0.0;
            m_goal_rached = true;
            m_control_publisher->publish(control_msg);
            return;
        }
        m_lateral_controller->set_trajectory(m_segments[m_current_segment_index]);

        return;
    }

    else
    {
        control_msg.speed = m_control_commands.m_longitudinal_commands.m_speed;
    }

    m_control_publisher->publish(control_msg);
    auto look_ahead_point = m_lateral_controller->get_look_ahead_point();

    geometry_msgs::msg::PoseStamped point_msg;
    point_msg.header.stamp = this->get_clock()->now();
    point_msg.header.frame_id = "map";
    point_msg.pose.position.x = look_ahead_point.m_x;
    point_msg.pose.position.y = look_ahead_point.m_y;
    point_msg.pose.position.z = look_ahead_point.m_z;

    m_look_ahead_point_pub->publish(point_msg);
}

std::vector<navigation::interfaces::Trajectory>
NavigationTrajectoryFollowerNode::split_trajectory_by_direction(
    const navigation::interfaces::Trajectory& full_traj)
{
    std::vector<navigation::interfaces::Trajectory> segments;

    if (full_traj.m_trajectory.empty()) return segments;

    navigation::interfaces::Trajectory current_segment;

    bool current_reverse = false;
    for (const auto& wp : full_traj.m_trajectory)
    {
        if (std::abs(wp.m_vel) > 1e-3)
        {
            current_reverse = wp.m_vel < 0;
            break;
        }
    }

    for (const auto& wp : full_traj.m_trajectory)
    {
        bool reverse = current_reverse;

        if (std::abs(wp.m_vel) > 1e-3) reverse = wp.m_vel < 0;

        if (!current_segment.m_trajectory.empty() && reverse != current_reverse)
        {
            segments.push_back(current_segment);
            current_segment = navigation::interfaces::Trajectory();
        }

        current_segment.m_trajectory.push_back(wp);
        current_reverse = reverse;
    }

    if (!current_segment.m_trajectory.empty()) segments.push_back(current_segment);

    return segments;
}
