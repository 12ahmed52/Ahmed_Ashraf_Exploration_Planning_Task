#pragma once

#include <vector>

#include "navigation_interfaces/navigation_interfaces.hpp"

namespace navigation
{
namespace velocity_generation
{
/**
 * @brief Class for generating S-curve velocity profiles for a trajectory.
 *
 * This planner applies S-curve velocity profiles to a given trajectory, taking
 * into account limits on velocity, acceleration, and jerk. The S-curve profile
 * ensures smooth motion, avoiding abrupt changes in acceleration.
 */
class SCurveVelocityPlanner
{
   public:
    /**
     * @brief Structure to hold motion constraints.
     */
    struct Limits
    {
        double max_vel{};  /**< Maximum allowed velocity [m/s] */
        double max_acc{};  /**< Maximum allowed acceleration [m/s^2] */
        double max_jerk{}; /**< Maximum allowed jerk [m/s^3] */
        double min_vel{};  /**< Minimum allowed velocity [m/s] */
    };

    /**
     * @brief Construct a new SCurveVelocityPlanner object with specified limits.
     * @param limits Motion constraints for velocity, acceleration, and jerk.
     */
    explicit SCurveVelocityPlanner(Limits limits);

    /**
     * @brief Apply an S-curve velocity profile to a trajectory.
     *
     * Modifies the input trajectory by assigning velocities to each waypoint
     * according to an S-curve profile. The yaw is used to determine motion direction.
     *
     * @param traj Trajectory to modify.
     * @param yaw Current yaw angle [rad] for motion direction calculation.
     */
    void apply_velocity_profile(interfaces::Trajectory& traj, const double yaw);

   private:
    /**
     * @brief Structure to represent a segment of motion within a trajectory.
     */
    struct Segment
    {
        int start;     /**< Index of segment start waypoint */
        int end;       /**< Index of segment end waypoint */
        int direction; /**< Motion direction (+1 forward, -1 backward) */
    };

    Limits m_limits; /**< Motion limits */

    /**
     * @brief Compute the Euclidean distance between two waypoints.
     * @param a First waypoint
     * @param b Second waypoint
     * @return Distance between waypoints [m]
     */
    double compute_distance(const interfaces::WayPoint& a, const interfaces::WayPoint& b);

    /**
     * @brief Detect the motion direction based on three consecutive waypoints.
     * @param p0 First waypoint
     * @param p1 Second waypoint
     * @param p2 Third waypoint
     * @return +1 if moving forward, -1 if moving backward
     */
    int detect_motion_direction(const interfaces::WayPoint& p0, const interfaces::WayPoint& p1,
                                const interfaces::WayPoint& p2);

    /**
     * @brief Split the trajectory into segments with consistent motion direction.
     * @param traj Trajectory to split
     * @param yaw Current yaw angle [rad]
     * @return Vector of segments
     */
    std::vector<Segment> split_segments(interfaces::Trajectory& traj, const double yaw);

    /**
     * @brief Assign S-curve velocities to a specific segment of the trajectory.
     * @param traj Trajectory to modify
     * @param start Start index of the segment
     * @param end End index of the segment
     * @param direction Motion direction (+1 forward, -1 backward)
     */
    void assign_segment_scurve(interfaces::Trajectory& traj, int start, int end, int direction);

    /**
     * @brief Solve for the peak velocity reachable given the segment length and limits.
     * @param length Segment length [m]
     * @return Peak velocity [m/s]
     */
    double solve_peak_velocity(double length);

    /**
     * @brief Compute the S-curve velocity at a specific distance along a segment.
     * @param s Distance along the segment [m]
     * @param total_length Total length of the segment [m]
     * @param peak_velocity Maximum velocity for the segment [m/s]
     * @return Velocity at distance s [m/s]
     */
    double compute_scurve_velocity(double s, double total_length, double peak_velocity);
};

}  // namespace velocity_generation
}  // namespace navigation
