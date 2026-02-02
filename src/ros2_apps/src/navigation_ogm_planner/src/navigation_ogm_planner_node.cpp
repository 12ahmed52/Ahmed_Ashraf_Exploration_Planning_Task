#include "navigation_ogm_planner/navigation_ogm_planner_node.hpp"

NavigationOGMPlannerNode::NavigationOGMPlannerNode() : Node("navigation_ogm_planner_node")
{
    m_ogm_subscriber = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/ogm", 1, std::bind(&NavigationOGMPlannerNode::ogm_callback, this, std::placeholders::_1));

    m_odom_subscriber = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/ego_vehicle/odometry", 10,
        std::bind(&NavigationOGMPlannerNode::odom_callback, this, std::placeholders::_1));

    m_goal_subscriber = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/parking_slot_position", 1,
        std::bind(&NavigationOGMPlannerNode::goal_callback, this, std::placeholders::_1));

    m_path_publisher = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 1);

    m_serialized_path_publisher = this->create_publisher<std_msgs::msg::ByteMultiArray>(
        "/navigation/local_serialized_path", 1);

    double steering_angle = 35.0;
    int steering_angle_discrete_num = 4;
    double wheel_base = 4.0;
    double segment_length = 1.6;
    int segment_length_discrete_num = 4;
    double steering_penalty = 1.5;
    double steering_change_penalty = 1.5;
    double reversing_penalty = 3;
    double shot_distance = 8.0;

    m_hybrid_a_star = std::make_unique<navigation::ogm_planners::HybridAStar>(
        steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num,
        wheel_base, steering_penalty, reversing_penalty, steering_change_penalty, shot_distance);

    navigation::velocity_generation::SCurveVelocityPlanner::Limits limits;
    limits.max_vel = 3.0;
    limits.max_acc = 0.5;
    limits.max_jerk = 0.5;
    limits.min_vel = 1.0;
    m_velocity_profile_generator =
        std::make_unique<navigation::velocity_generation::SCurveVelocityPlanner>(limits);
}

void NavigationOGMPlannerNode::ogm_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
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

    m_hybrid_a_star->set_ogm(ogm);
}

void NavigationOGMPlannerNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    navigation::interfaces::Pose start_pose;

    start_pose.m_x = msg->pose.pose.position.x;
    start_pose.m_y = msg->pose.pose.position.y;
    start_pose.m_z = msg->pose.pose.position.z;

    start_pose.m_quat_orientation.m_x = msg->pose.pose.orientation.x;
    start_pose.m_quat_orientation.m_y = msg->pose.pose.orientation.y;
    start_pose.m_quat_orientation.m_z = msg->pose.pose.orientation.z;
    start_pose.m_quat_orientation.m_w = msg->pose.pose.orientation.w;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    double yaw = tf2::getYaw(q);

    start_pose.m_euler_orientation.m_yaw = yaw;
    m_initial_yaw = yaw;

    start_pose.m_x -= 2.0 * std::cos(yaw);
    start_pose.m_y -= 2.0 * std::sin(yaw);

    m_hybrid_a_star->set_start_state(start_pose);
}

void NavigationOGMPlannerNode::goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    navigation::interfaces::Pose goal_pose;

    goal_pose.m_x = msg->pose.position.x;
    goal_pose.m_y = msg->pose.position.y;
    goal_pose.m_z = msg->pose.position.z;

    goal_pose.m_quat_orientation.m_x = msg->pose.orientation.x;
    goal_pose.m_quat_orientation.m_y = msg->pose.orientation.y;
    goal_pose.m_quat_orientation.m_z = msg->pose.orientation.z;
    goal_pose.m_quat_orientation.m_w = msg->pose.orientation.w;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.orientation, q);
    double yaw = tf2::getYaw(q);

    goal_pose.m_euler_orientation.m_yaw = yaw;

    goal_pose.m_x -= 2.0 * std::cos(yaw);
    goal_pose.m_y -= 2.0 * std::sin(yaw);

    m_hybrid_a_star->set_goal_state(goal_pose);

    RCLCPP_INFO(this->get_logger(), "Goal pose set (rear axle): x=%.2f, y=%.2f, yaw=%.2f",
                goal_pose.m_x, goal_pose.m_y, goal_pose.m_euler_orientation.m_yaw);

    navigation::interfaces::Trajectory traj;
    if (m_hybrid_a_star->plan(traj))
    {
        RCLCPP_INFO(this->get_logger(), "Planning SUCCESS");

        nav_msgs::msg::Path path_msg = trajectory_to_path_msg(traj);

        m_velocity_profile_generator->apply_velocity_profile(traj, m_initial_yaw);

        m_path_publisher->publish(path_msg);

        std::vector<uint8_t> serialized_trajectory_data = traj.serialize();
        std_msgs::msg::ByteMultiArray serialized_trajectory_msg;
        serialized_trajectory_msg.data = serialized_trajectory_data;
        m_serialized_path_publisher->publish(serialized_trajectory_msg);
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "Planning FAILED");
    }
}

nav_msgs::msg::Path NavigationOGMPlannerNode::trajectory_to_path_msg(
    const navigation::interfaces::Trajectory &traj, const std::string &frame_id)
{
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = rclcpp::Clock().now();
    path_msg.header.frame_id = frame_id;

    for (const auto &wp : traj.m_trajectory)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;

        pose_stamped.header.stamp = path_msg.header.stamp;
        pose_stamped.header.frame_id = frame_id;

        pose_stamped.pose.position.x = wp.m_x;
        pose_stamped.pose.position.y = wp.m_y;
        pose_stamped.pose.position.z = wp.m_z;

        pose_stamped.pose.orientation.x = wp.m_quaternion_orientation.m_x;
        pose_stamped.pose.orientation.y = wp.m_quaternion_orientation.m_y;
        pose_stamped.pose.orientation.z = wp.m_quaternion_orientation.m_z;
        pose_stamped.pose.orientation.w = wp.m_quaternion_orientation.m_w;

        path_msg.poses.push_back(pose_stamped);
    }

    return path_msg;
}