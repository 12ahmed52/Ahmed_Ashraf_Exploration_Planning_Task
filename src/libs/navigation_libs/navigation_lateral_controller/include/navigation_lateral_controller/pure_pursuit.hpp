#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

#include "navigation_lateral_controller/lateral_controller_base.hpp"

namespace navigation
{
namespace lateral_controller
{

/**
 * @brief Classic Pure Pursuit lateral controller.
 *
 * Implements the Pure Pursuit algorithm to compute steering commands
 * that guide a vehicle along a given trajectory using a geometric
 * lookahead point.
 *
 * The controller supports dynamic lookahead distance updates and
 * rate-limited steering commands.
 */
class PurePursuit : public LateralControllerBase
{
   public:
    /**
     * @brief Default constructor.
     */
    PurePursuit() = default;

    /**
     * @brief Virtual destructor.
     */
    ~PurePursuit() override = default;

    /**
     * @brief Set the current vehicle state.
     *
     * @param vehicle_state Current vehicle pose, orientation, and motion state
     */
    void set_vehicle_state(const interfaces::VehicleState& vehicle_state) override;

    /**
     * @brief Set vehicle geometric and kinematic parameters.
     *
     * @param vehicle_info Vehicle parameters (wheelbase, limits, etc.)
     */
    void set_vehicle_info(const interfaces::VehicleInfo& vehicle_info) override;

    /**
     * @brief Set the reference trajectory to follow.
     *
     * Resets internal indices when a new trajectory is provided.
     *
     * @param trajectory Trajectory consisting of ordered waypoints
     */
    void set_trajectory(const interfaces::Trajectory& trajectory) override;

    /**
     * @brief Compute lateral control commands using Pure Pursuit.
     *
     * Calculates the lookahead point, transforms it into the vehicle
     * frame, and computes the desired steering angle.
     *
     * @param control_commands Output structure for computed control commands
     */
    void solve(interfaces::ControlCommands& control_commands) override;

    /**
     * @brief Set the lookahead distance.
     *
     * @param lookahead_distance Desired lookahead distance (meters)
     */
    void set_lookahead_distance(const double& lookahead_distance);

    /**
     * @brief Get the current lookahead waypoint.
     *
     * @return Lookahead waypoint in global frame
     */
    interfaces::WayPoint get_look_ahead_point() const;

    /**
     * @brief Check whether the goal has been reached.
     *
     * @param threshold Distance threshold to goal (meters)
     * @return True if the goal is reached, false otherwise
     */
    bool is_goal_reached(double threshold);

   protected:
    /** Index of the current starting waypoint */
    size_t m_start_index{};

    /** Index used for curvature-based lookahead */
    size_t m_start_index_curvature{0};

    /** Current lookahead distance (meters) */
    double m_lookahead_distance{0.5};

    /** Timestamp of previous control update (seconds) */
    double m_last_time{};

    /** Steering angle from previous control cycle (radians) */
    double m_previous_steering_angle{};

    /** Flag indicating whether the goal has been reached */
    bool m_goal_reached{false};

    /** Flag indicating a newly received trajectory */
    bool m_new_path{false};

    /** Current vehicle state */
    interfaces::VehicleState m_vehicle_state;

    /** Vehicle geometric and dynamic parameters */
    interfaces::VehicleInfo m_vehicle_info;

    /** Reference trajectory */
    interfaces::Trajectory m_trajectory;

    /** Cached lookahead waypoint */
    interfaces::WayPoint m_look_ahead_point;

    /**
     * @brief Set lateral control commands to zero.
     *
     * @param lateral_commands Output lateral command structure
     */
    void set_zero_lateral_commands(interfaces::LateralCommands& lateral_commands);

    /**
     * @brief Find the lookahead point on the trajectory.
     *
     * Searches forward along the trajectory to find a waypoint
     * approximately at the specified lookahead distance.
     *
     * @param vehicle_x Vehicle x-position in map frame
     * @param vehicle_y Vehicle y-position in map frame
     * @param theta Vehicle yaw angle (radians)
     * @param lookahead_index Output index of the lookahead waypoint
     * @param look_ahead_distance Lookahead distance (meters)
     * @param start_index Index to start searching from (updated on success)
     */
    void find_lookahead_point(double vehicle_x, double vehicle_y, double theta,
                              size_t& lookahead_index, double look_ahead_distance,
                              size_t& start_index);

    /**
     * @brief Transform a global waypoint into the vehicle frame.
     *
     * @param vehicle_x Vehicle x-position in map frame
     * @param vehicle_y Vehicle y-position in map frame
     * @param vehicle_yaw Vehicle yaw angle (radians)
     * @param point Waypoint in global frame
     * @param x_r Output x-coordinate in vehicle frame
     * @param y_r Output y-coordinate in vehicle frame
     */
    void transform_to_vehicle_frame(double vehicle_x, double vehicle_y, double vehicle_yaw,
                                    const interfaces::WayPoint& point, double& x_r, double& y_r);

    /**
     * @brief Compute steering angle using Pure Pursuit geometry.
     *
     * @param x_r Lookahead x-coordinate in vehicle frame
     * @param y_r Lookahead y-coordinate in vehicle frame
     * @return Desired steering angle (radians)
     */
    double compute_steering_angle(double x_r, double y_r);

    /**
     * @brief Get the current time in seconds.
     *
     * @return Current time (seconds)
     */
    double get_current_time();

    /**
     * @brief Apply steering angle and rate limits.
     *
     * @param desired_angle Desired steering angle (radians)
     * @param dt Time step (seconds)
     * @param current_steering_angle Current steering angle (radians)
     * @param lateral_commands Output lateral command structure
     */
    void set_lateral_commands(double desired_angle, double dt, double current_steering_angle,
                              interfaces::LateralCommands& lateral_commands);
};

}  // namespace lateral_controller
}  // namespace navigation
