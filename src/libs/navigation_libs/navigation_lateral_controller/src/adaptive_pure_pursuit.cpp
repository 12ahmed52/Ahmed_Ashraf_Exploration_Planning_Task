#include "navigation_lateral_controller/adaptive_pure_pursuit.hpp"

#include <iostream>

namespace navigation
{
namespace lateral_controller
{

/**
 * @brief Compute an adaptive lookahead distance.
 *
 * The lookahead distance is adjusted based on vehicle velocity and
 * path curvature, then rate-limited to ensure smooth transitions
 * between control cycles.
 *
 * The resulting lookahead distance is clamped between configured
 * minimum and maximum limits.
 *
 * @param curvature Path curvature at the target lookahead point
 * @param velocity Current vehicle longitudinal velocity
 * @return Updated lookahead distance (meters)
 */
double AdaptivePurePursuit::calculate_lookahead_distace(const double curvature,
                                                        const double velocity)
{
    // Step 1: Calculate target lookahead distance
    double target_lookahead_distance =
        m_ld_velocity_ratio * velocity - std::abs(m_ld_curvature_ratio * curvature);

    target_lookahead_distance = std::max(m_min_lookahead_distance, target_lookahead_distance);
    target_lookahead_distance = std::min(m_max_lookahead_distance, target_lookahead_distance);

    // Step 2: Limit the rate of change
    double delta = target_lookahead_distance - m_lookahead_distance;
    if (delta > 0)
    {
        // Increasing — clamp by m_increase_rate
        delta = std::min(delta, m_increase_rate);
    }
    else
    {
        // Decreasing — clamp by m_decrease_rate
        delta = std::max(delta, -m_decrease_rate);
    }

    double lookahead_distance = m_lookahead_distance + delta;

    // Step 3: Store for next call
    m_lookahead_distance = lookahead_distance;

    return lookahead_distance;
}

/**
 * @brief Find a lookahead point based on a curvature-adaptive distance.
 *
 * Iterates through the trajectory starting from @p start_index and finds
 * the waypoint whose distance from the vehicle is closest to the desired
 * lookahead distance while remaining ahead of the vehicle.
 *
 * If no valid waypoint is found, the last waypoint in the trajectory
 * is selected.
 *
 * @param vehicle_x Vehicle x-position in map frame
 * @param vehicle_y Vehicle y-position in map frame
 * @param theta Vehicle heading (radians)
 * @param lookahead_index Output index of the selected lookahead waypoint
 * @param look_ahead_distance Desired lookahead distance (meters)
 * @param start_index Index from which the search begins (updated on success)
 * @return True if a valid lookahead point was found, false otherwise
 */
bool AdaptivePurePursuit::find_lookahead_curvature_point(double vehicle_x, double vehicle_y,
                                                         double theta, size_t& lookahead_index,
                                                         double look_ahead_distance,
                                                         size_t& start_index)
{
    const auto& trajectory = m_trajectory.m_trajectory;

    if (trajectory.empty())
    {
        return false;
    }

    size_t prev_start_index = start_index;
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
        // Fallback: use the last waypoint
        lookahead_index = trajectory.size() - 1;
        start_index = lookahead_index;
    }

    return found;
}

/**
 * @brief Solve the adaptive pure pursuit control problem.
 *
 * Computes the lookahead curvature point, updates the adaptive lookahead
 * distance and target longitudinal velocity, then delegates lateral
 * control computation to the base PurePursuit controller.
 *
 * The final longitudinal velocity command is overridden using the
 * trajectory-defined velocity profile.
 *
 * @param control_commands Output structure for computed control commands
 */
void AdaptivePurePursuit::solve(interfaces::ControlCommands& control_commands)
{
    // Determine curvature at lookahead point
    size_t lookahead_index = 0;

    find_lookahead_curvature_point(m_vehicle_state.m_pose_x, m_vehicle_state.m_pose_y,
                                   m_vehicle_state.m_euler_orientation.m_yaw, lookahead_index,
                                   m_lookahead_curvature, m_start_index_curvature);

    double curvature = m_trajectory.m_trajectory[lookahead_index].m_curvature;

    // Update adaptive lookahead distance
    m_lookahead_distance = calculate_lookahead_distace(curvature, m_vehicle_state.m_velocity);

    // Update longitudinal velocity target
    m_longitudinal_velocity = m_trajectory.m_trajectory[m_start_index_curvature].m_vel;

    // Solve lateral control using base Pure Pursuit
    PurePursuit::solve(control_commands);

    // Override longitudinal command
    control_commands.m_longitudinal_commands.m_speed = m_longitudinal_velocity;

    // Handle reverse motion steering inversion
    if (control_commands.m_longitudinal_commands.m_speed < 0)
    {
        control_commands.m_lateral_commands.m_steering_angle =
            -control_commands.m_lateral_commands.m_steering_angle;
    }
}

}  // namespace lateral_controller
}  // namespace navigation
