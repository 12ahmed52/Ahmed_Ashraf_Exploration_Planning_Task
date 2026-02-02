#include "navigation_velocity_profile/s_curve_velocity_profile.hpp"

#include <algorithm>
#include <cmath>

namespace navigation
{
namespace velocity_generation
{

/**
 * @brief Construct a new SCurveVelocityPlanner object with specified limits.
 * @param limits Motion constraints for velocity, acceleration, and jerk.
 */
SCurveVelocityPlanner::SCurveVelocityPlanner(Limits limits) : m_limits(limits) {}

/**
 * @brief Apply an S-curve velocity profile to a trajectory.
 *
 * The trajectory is split into segments based on motion direction. Each segment
 * is assigned an S-curve velocity profile that respects the maximum velocity,
 * acceleration, and jerk constraints. A minimum velocity is enforced.
 *
 * @param traj Trajectory to modify.
 * @param yaw Current yaw angle [rad] for motion direction calculation.
 */
void SCurveVelocityPlanner::apply_velocity_profile(interfaces::Trajectory& traj, const double yaw)
{
    if (traj.m_trajectory.size() < 2) return;

    auto segments = split_segments(traj, yaw);

    for (const auto& seg : segments)
    {
        assign_segment_scurve(traj, seg.start, seg.end, seg.direction);
    }
}

/**
 * @brief Compute the Euclidean distance between two waypoints.
 *
 * Uses the 2D distance formula.
 *
 * @param a First waypoint
 * @param b Second waypoint
 * @return Distance between waypoints [m]
 */
double SCurveVelocityPlanner::compute_distance(const interfaces::WayPoint& a,
                                               const interfaces::WayPoint& b)
{
    return std::hypot(b.m_x - a.m_x, b.m_y - a.m_y);
}

/**
 * @brief Detect motion direction based on three consecutive waypoints.
 *
 * Computes the dot product between two consecutive segments.
 * If the dot product is positive, motion is in the same direction (+1),
 * otherwise direction is reversed (-1).
 *
 * @param p0 First waypoint
 * @param p1 Second waypoint
 * @param p2 Third waypoint
 * @return +1 if moving forward, -1 if moving backward
 */
int SCurveVelocityPlanner::detect_motion_direction(const interfaces::WayPoint& p0,
                                                   const interfaces::WayPoint& p1,
                                                   const interfaces::WayPoint& p2)
{
    double dx1 = p1.m_x - p0.m_x;
    double dy1 = p1.m_y - p0.m_y;
    double dx2 = p2.m_x - p1.m_x;
    double dy2 = p2.m_y - p1.m_y;

    return ((dx1 * dx2 + dy1 * dy2) >= 0) ? 1 : -1;
}

/**
 * @brief Split the trajectory into segments with consistent motion direction.
 *
 * A new segment is created whenever a cusp or change in direction is detected.
 *
 * @param traj Trajectory to split
 * @param yaw Current yaw angle [rad]
 * @return Vector of trajectory segments with consistent direction
 */
std::vector<SCurveVelocityPlanner::Segment> SCurveVelocityPlanner::split_segments(
    interfaces::Trajectory& traj, const double yaw)
{
    std::vector<Segment> segments;

    if (traj.m_trajectory.size() < 2) return segments;

    const auto& p0 = traj.m_trajectory[0];
    const auto& p1 = traj.m_trajectory[1];

    double path_dx = p1.m_x - p0.m_x;
    double path_dy = p1.m_y - p0.m_y;

    double hx = std::cos(yaw);
    double hy = std::sin(yaw);

    double dot_heading = path_dx * hx + path_dy * hy;
    int current_dir = (dot_heading >= 0.0) ? 1 : -1;

    int start = 0;

    for (size_t i = 1; i < traj.m_trajectory.size() - 1; i++)
    {
        const auto& prev = traj.m_trajectory[i - 1];
        const auto& curr = traj.m_trajectory[i];
        const auto& next = traj.m_trajectory[i + 1];

        double dx1 = curr.m_x - prev.m_x;
        double dy1 = curr.m_y - prev.m_y;
        double dx2 = next.m_x - curr.m_x;
        double dy2 = next.m_y - curr.m_y;

        double dot = dx1 * dx2 + dy1 * dy2;

        if (dot < 0.0)  // cusp detected
        {
            segments.push_back({start, (int) i, current_dir});
            start = i;
            current_dir *= -1;
        }
    }

    segments.push_back({start, (int) traj.m_trajectory.size() - 1, current_dir});

    return segments;
}

/**
 * @brief Assign S-curve velocities to a trajectory segment.
 *
 * Computes the cumulative distance along the segment and applies a
 * velocity profile respecting acceleration, jerk, and maximum velocity.
 *
 * @param traj Trajectory to modify
 * @param start Start index of the segment
 * @param end End index of the segment
 * @param direction Motion direction (+1 forward, -1 backward)
 */
void SCurveVelocityPlanner::assign_segment_scurve(interfaces::Trajectory& traj, int start, int end,
                                                  int direction)
{
    int N = end - start + 1;
    if (N < 2) return;

    std::vector<double> s(N, 0.0);

    for (int i = 1; i < N; i++)
    {
        s[i] = s[i - 1] +
               compute_distance(traj.m_trajectory[start + i - 1], traj.m_trajectory[start + i]);
    }

    double total_length = s.back();
    double peak_velocity = solve_peak_velocity(total_length);

    for (int i = 0; i < N; i++)
    {
        double v = compute_scurve_velocity(s[i], total_length, peak_velocity);

        // Enforce minimum velocity magnitude
        v = std::max(v, m_limits.min_vel);

        traj.m_trajectory[start + i].m_vel = direction * v;
    }
}

/**
 * @brief Solve for the peak velocity reachable given the segment length.
 *
 * Uses the acceleration and jerk limits to determine if the maximum velocity
 * can be reached, or if a lower peak velocity is required for short segments.
 *
 * @param length Segment length [m]
 * @return Peak velocity for the segment [m/s]
 */
double SCurveVelocityPlanner::solve_peak_velocity(double length)
{
    double t_j = m_limits.max_acc / m_limits.max_jerk;
    double d_min = m_limits.max_acc * t_j * t_j;

    if (length < 2.0 * d_min)
    {
        return std::cbrt(length * m_limits.max_jerk);
    }

    return m_limits.max_vel;
}

/**
 * @brief Compute the S-curve velocity at a specific distance along a segment.
 *
 * For the first half of the segment, velocity increases with acceleration.
 * For the second half, velocity decreases symmetrically to ensure smooth stop.
 * Peak velocity is capped at the maximum allowed or calculated peak.
 *
 * @param s Distance along the segment [m]
 * @param total_length Total segment length [m]
 * @param peak_velocity Maximum velocity [m/s]
 * @return Velocity at distance s [m/s]
 */
double SCurveVelocityPlanner::compute_scurve_velocity(double s, double total_length,
                                                      double peak_velocity)
{
    double half = total_length / 2.0;

    double v;
    if (s <= half)
    {
        v = std::sqrt(2.0 * m_limits.max_acc * s);
    }
    else
    {
        double s_rem = total_length - s;
        v = std::sqrt(2.0 * m_limits.max_acc * s_rem);
    }

    if (v > peak_velocity) v = peak_velocity;

    return v;
}

}  // namespace velocity_generation
}  // namespace navigation
