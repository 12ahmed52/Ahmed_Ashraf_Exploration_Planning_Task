#include "navigation_lateral_controller/pure_pursuit.hpp"

#include <iostream>

namespace navigation
{
namespace lateral_controller
{

/**
 * @brief Set the current vehicle state.
 *
 * Stores the latest vehicle pose, orientation, and motion state
 * used by the controller.
 *
 * @param vehicle_state Current vehicle state
 */
void PurePursuit::set_vehicle_state(const interfaces::VehicleState& vehicle_state)
{
    m_vehicle_state = vehicle_state;
}

/**
 * @brief Set vehicle geometric and kinematic parameters.
 *
 * @param vehicle_info Vehicle dimensions and steering constraints
 */
void PurePursuit::set_vehicle_info(const interfaces::VehicleInfo& vehicle_info)
{
    m_vehicle_info = vehicle_info;
}

/**
 * @brief Set a new trajectory to follow.
 *
 * Resets internal indices and goal state when a new path is received.
 *
 * @param trajectory Reference trajectory
 */
void PurePursuit::set_trajectory(const interfaces::Trajectory& trajectory)
{
    m_trajectory = interfaces::Trajectory();
    m_trajectory = trajectory;
    m_start_index = 0;
    m_start_index_curvature = 0;
    m_goal_reached = false;
    m_new_path = true;
}

/**
 * @brief Set the lookahead distance used by Pure Pursuit.
 *
 * @param lookahead_distance Lookahead distance (meters)
 */
void PurePursuit::set_lookahead_distance(const double& lookahead_distance)
{
    m_lookahead_distance = lookahead_distance;
}

/**
 * @brief Compute lateral control commands using Pure Pursuit.
 *
 * Steps:
 * 1. Compute rear-axle position
 * 2. Find lookahead waypoint
 * 3. Transform waypoint into vehicle frame
 * 4. Compute desired steering angle
 * 5. Apply smoothing and rate limits
 *
 * @param control_commands Output control commands
 */
void PurePursuit::solve(interfaces::ControlCommands& control_commands)
{
    static size_t start_index = 0;
    if (m_new_path)
    {
        start_index = 0;
        m_new_path = false;
    }

    double current_time = get_current_time();
    double dt = current_time - m_last_time;
    if (dt <= 0.0)
    {
        dt = 1e-3;
    }

    const double vehicle_x = m_vehicle_state.m_pose_x;
    const double vehicle_y = m_vehicle_state.m_pose_y;
    const double vehicle_yaw = m_vehicle_state.m_euler_orientation.m_yaw;

    // Rear axle position
    double rear_x = vehicle_x - m_vehicle_info.m_lr * std::cos(vehicle_yaw);
    double rear_y = vehicle_y - m_vehicle_info.m_lr * std::sin(vehicle_yaw);

    size_t lookahead_index = 0;
    find_lookahead_point(rear_x, rear_y, vehicle_yaw, lookahead_index, m_lookahead_distance,
                         start_index);

    m_look_ahead_point = m_trajectory.m_trajectory[lookahead_index];

    double x_r, y_r;
    transform_to_vehicle_frame(rear_x, rear_y, vehicle_yaw, m_look_ahead_point, x_r, y_r);

    double desired_angle = compute_steering_angle(x_r, y_r);

    set_lateral_commands(desired_angle, dt, m_vehicle_state.m_current_steering_angle,
                         control_commands.m_lateral_commands);

    m_last_time = current_time;
}

/**
 * @brief Set lateral commands to zero.
 *
 * @param lateral_commands Lateral command output
 */
void PurePursuit::set_zero_lateral_commands(interfaces::LateralCommands& lateral_commands)
{
    lateral_commands.m_steering_angle = 0.0;
    lateral_commands.m_steering_rate = 0.0;
}

/**
 * @brief Find the lookahead point on the trajectory.
 *
 * Searches forward along the trajectory to find a waypoint whose
 * distance to the vehicle is closest to the desired lookahead distance.
 *
 * If no suitable point is found, the final waypoint is selected.
 *
 * @param vehicle_x Vehicle x-position (rear axle)
 * @param vehicle_y Vehicle y-position (rear axle)
 * @param theta Vehicle yaw angle (radians)
 * @param lookahead_index Output lookahead index
 * @param look_ahead_distance Lookahead distance (meters)
 * @param start_index Start index for search (updated internally)
 */
void PurePursuit::find_lookahead_point(double vehicle_x, double vehicle_y, double theta,
                                       size_t& lookahead_index, double look_ahead_distance,
                                       size_t& start_index)
{
    const auto& trajectory = m_trajectory.m_trajectory;

    if (trajectory.empty())
    {
        std::cout << "[PP] Trajectory is empty!" << std::endl;
        return;
    }

    start_index = std::min(start_index, trajectory.size() - 1);

    double best_diff = std::numeric_limits<double>::max();
    size_t best_index = start_index;
    bool found = false;

    for (size_t i = start_index; i < trajectory.size(); ++i)
    {
        const auto& wp = trajectory[i];

        double dx = wp.m_x - vehicle_x;
        double dy = wp.m_y - vehicle_y;
        double distance = std::sqrt(dx * dx + dy * dy);
        double diff = std::abs(distance - look_ahead_distance);

        if (distance >= look_ahead_distance && diff < best_diff)
        {
            best_diff = diff;
            best_index = i;
            found = true;
        }
    }

    if (found)
    {
        lookahead_index = best_index;
        start_index = best_index;
    }
    else
    {
        lookahead_index = trajectory.size() - 1;
        start_index = lookahead_index;
    }
}

/**
 * @brief Transform a waypoint from global frame to vehicle frame.
 *
 * @param vehicle_x Vehicle x-position
 * @param vehicle_y Vehicle y-position
 * @param vehicle_yaw Vehicle yaw angle (radians)
 * @param point Waypoint in global frame
 * @param x_r Output x-coordinate in vehicle frame
 * @param y_r Output y-coordinate in vehicle frame
 */
void PurePursuit::transform_to_vehicle_frame(double vehicle_x, double vehicle_y, double vehicle_yaw,
                                             const interfaces::WayPoint& point, double& x_r,
                                             double& y_r)
{
    const double dx = point.m_x - vehicle_x;
    const double dy = point.m_y - vehicle_y;

    const double cos_yaw = std::cos(-vehicle_yaw);
    const double sin_yaw = std::sin(-vehicle_yaw);

    x_r = cos_yaw * dx - sin_yaw * dy;
    y_r = sin_yaw * dx + cos_yaw * dy;
}

/**
 * @brief Compute steering angle using Pure Pursuit geometry.
 *
 * Uses the geometric relationship:
 * @f[
 * \delta = \tan^{-1}\left(\frac{2 L y_r}{L_d^2}\right)
 * @f]
 *
 * @param x_r Lookahead x-coordinate in vehicle frame
 * @param y_r Lookahead y-coordinate in vehicle frame
 * @return Desired steering angle (radians)
 */
double PurePursuit::compute_steering_angle(double x_r, double y_r)
{
    const double ld_sq = x_r * x_r + y_r * y_r;
    if (ld_sq < 1e-6)
    {
        return 0.0;
    }

    return std::atan2(2 * (m_vehicle_info.m_lf + m_vehicle_info.m_lr) * y_r, ld_sq);
}

/**
 * @brief Get the current system time in seconds.
 *
 * @return Current time (seconds)
 */
double PurePursuit::get_current_time()
{
    using namespace std::chrono;
    auto now = high_resolution_clock::now();
    auto epoch = now.time_since_epoch();
    return duration_cast<duration<double>>(epoch).count();
}

/**
 * @brief Apply steering smoothing and rate limits.
 *
 * Applies first-order filtering and clamps steering angle
 * and steering rate based on vehicle limits.
 *
 * @param desired_angle Desired steering angle (radians)
 * @param dt Time step (seconds)
 * @param current_steering_angle Current steering angle (radians)
 * @param lateral_commands Output lateral commands
 */
void PurePursuit::set_lateral_commands(double desired_angle, double dt,
                                       double current_steering_angle,
                                       interfaces::LateralCommands& lateral_commands)
{
    dt = std::max(dt, 1e-3);

    double tau = 0.1;  ///< Steering smoothing time constant
    double smooth_angle =
        current_steering_angle + (dt / (tau + dt)) * (desired_angle - current_steering_angle);

    double angle_error = smooth_angle - current_steering_angle;
    double previous_steering_rate = (current_steering_angle - m_previous_steering_angle) / dt;

    double kp = 1.0;  ///< Proportional gain
    double kd = 0.1;  ///< Derivative gain

    double raw_steering_rate = kp * angle_error - kd * previous_steering_rate;

    double steering_rate = std::clamp(raw_steering_rate, -m_vehicle_info.m_max_steering_rate,
                                      m_vehicle_info.m_max_steering_rate);

    lateral_commands.m_steering_angle = desired_angle;
    lateral_commands.m_steering_rate = steering_rate;

    m_previous_steering_angle = current_steering_angle;
}

/**
 * @brief Get the currently selected lookahead waypoint.
 *
 * @return Lookahead waypoint
 */
interfaces::WayPoint PurePursuit::get_look_ahead_point() const
{
    return m_look_ahead_point;
}

/**
 * @brief Check whether the vehicle has reached the goal.
 *
 * The goal is considered reached when the rear axle
 * is within a specified distance threshold of the final waypoint.
 *
 * @param threshold Distance threshold (meters)
 * @return True if goal is reached, false otherwise
 */
bool PurePursuit::is_goal_reached(double threshold)
{
    if (m_trajectory.m_trajectory.empty())
    {
        return false;
    }

    if (!m_goal_reached)
    {
        const auto& last_waypoint = m_trajectory.m_trajectory.back();

        double yaw = m_vehicle_state.m_euler_orientation.m_yaw;

        double rear_x = m_vehicle_state.m_pose_x - m_vehicle_info.m_lr * std::cos(yaw);
        double rear_y = m_vehicle_state.m_pose_y - m_vehicle_info.m_lr * std::sin(yaw);

        double dx = last_waypoint.m_x - rear_x;
        double dy = last_waypoint.m_y - rear_y;

        double distance_to_goal = std::sqrt(dx * dx + dy * dy);

        if (distance_to_goal < threshold)
        {
            m_goal_reached = true;
        }
    }

    return m_goal_reached;
}

}  // namespace lateral_controller
}  // namespace navigation
