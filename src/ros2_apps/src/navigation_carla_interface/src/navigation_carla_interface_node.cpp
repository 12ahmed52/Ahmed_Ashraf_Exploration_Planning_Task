#include "navigation_carla_interface/navigation_carla_interface_node.hpp"

CarlaInterfaceNode::CarlaInterfaceNode() : Node("carla_interface_node")
{
    m_control_subscriber = this->create_subscription<ackermann_msgs::msg::AckermannDrive>(
        "/navigation/control_command", 1,
        std::bind(&CarlaInterfaceNode::control_callback, this, std::placeholders::_1));

    m_carla_control_publisher = this->create_publisher<carla_msgs::msg::CarlaEgoVehicleControl>(
        "/carla/ego_vehicle/vehicle_control_cmd", 1);

    m_carla_odometry_subscriper = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/ego_vehicle/odometry", 1,
        std::bind(&CarlaInterfaceNode::carla_odometry_callback, this, std::placeholders::_1));

    m_target_velocity_pub =
        this->create_publisher<std_msgs::msg::Float64>("/navigation/target_velocity", 1);

    m_longitudinal_controller = std::make_unique<navigation::longitudinal_controller::PID>();
    m_longitudinal_controller->set_pid_parameters(0.5, 0.1, 0.0, 1.0, -1.0);

    RCLCPP_INFO(this->get_logger(), "Carla Interface Node has been initialized.");
}

void CarlaInterfaceNode::control_callback(const ackermann_msgs::msg::AckermannDrive::SharedPtr msg)
{
    carla_msgs::msg::CarlaEgoVehicleControl control_msg;

    constexpr float MAX_STEERING_ANGLE_RAD = 1.22 / 2;
    double clamped_angle =
        std::clamp(msg->steering_angle, -MAX_STEERING_ANGLE_RAD, MAX_STEERING_ANGLE_RAD);

    // CARLA steer is normalized [-1,1], flip for steering direction if needed
    control_msg.steer = -1.0 * clamped_angle / MAX_STEERING_ANGLE_RAD;

    double current_velocity = m_current_odometry.twist.twist.linear.x;
    double commanded_velocity = msg->speed;

    // Publish target velocity for monitoring or longitudinal controller
    std_msgs::msg::Float64 target_velocity_msg;
    target_velocity_msg.data = commanded_velocity;
    std::cout << "Command Velocity: " << commanded_velocity << std::endl;
    m_target_velocity_pub->publish(target_velocity_msg);

    // Update longitudinal controller
    m_longitudinal_controller->update_current_state(std::abs(current_velocity));
    m_longitudinal_controller->update_target_setpoint(std::abs(commanded_velocity));
    std::cout << "Error:" << current_velocity - commanded_velocity << std::endl;
    auto longitudinal_result = m_longitudinal_controller->solve();

    // Determine forward or reverse

    if (commanded_velocity >= 0)
    {
        // Forward
        control_msg.reverse = false;
        if (longitudinal_result >= 0)
        {
            control_msg.throttle = longitudinal_result;
            control_msg.brake = 0.0;
        }
        else
        {
            control_msg.throttle = 0.0;
            control_msg.brake = 0.0;  //-1.0 * longitudinal_result;
        }
    }
    else
    {
        // Reverse
        control_msg.reverse = true;
        control_msg.steer = 1.0 * clamped_angle / MAX_STEERING_ANGLE_RAD;
        if (longitudinal_result >= 0)
        {
            control_msg.throttle = longitudinal_result;  // throttle always positive
            control_msg.brake = 0.0;
        }
        else
        {
            control_msg.throttle = 0.0;
            control_msg.brake = 0.0;  //-1.0 * longitudinal_result;
        }
    }

    if (commanded_velocity == 0)
    {
        control_msg.brake = 1.0;
    }
    m_carla_control_publisher->publish(control_msg);
}

void CarlaInterfaceNode::carla_odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    // Save current odometry
    m_current_odometry = *msg;
}