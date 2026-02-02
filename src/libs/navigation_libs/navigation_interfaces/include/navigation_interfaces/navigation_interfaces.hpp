#pragma once

#include <cmath>
#include <sstream>
#include <vector>

namespace navigation
{
namespace interfaces
{

/**
 * @brief Euler angle representation of orientation.
 *
 * Angles are expressed in radians using roll–pitch–yaw convention.
 */
class EulerAngles
{
   public:
    /**
     * @brief Default constructor.
     */
    EulerAngles() = default;

    /**
     * @brief Construct Euler angles.
     *
     * @param roll Roll angle (radians)
     * @param pitch Pitch angle (radians)
     * @param yaw Yaw angle (radians)
     */
    EulerAngles(double roll, double pitch, double yaw);

    /**
     * @brief Serialize Euler angles into a byte buffer.
     *
     * @return Serialized data
     */
    std::vector<uint8_t> serialize() const;

    /**
     * @brief Deserialize Euler angles from a byte buffer.
     *
     * @param data Serialized data
     */
    void deserialize(const std::vector<uint8_t>& data);

    double m_roll{};   ///< Roll angle (radians)
    double m_pitch{};  ///< Pitch angle (radians)
    double m_yaw{};    ///< Yaw angle (radians)
};

/**
 * @brief Quaternion representation of orientation.
 */
class Quaternions
{
   public:
    /**
     * @brief Default constructor.
     */
    Quaternions() = default;

    /**
     * @brief Construct a quaternion.
     *
     * @param x X component
     * @param y Y component
     * @param z Z component
     * @param w W component
     */
    Quaternions(double x, double y, double z, double w);

    /**
     * @brief Serialize quaternion into a byte buffer.
     *
     * @return Serialized data
     */
    std::vector<uint8_t> serialize() const;

    /**
     * @brief Deserialize quaternion from a byte buffer.
     *
     * @param data Serialized data
     */
    void deserialize(const std::vector<uint8_t>& data);

    double m_x{};   ///< X component
    double m_y{};   ///< Y component
    double m_z{};   ///< Z component
    double m_w{1};  ///< W component
};

/**
 * @brief A single waypoint along a planned trajectory.
 *
 * Contains spatial, geometric, kinematic, and orientation information.
 */
class WayPoint
{
   public:
    /**
     * @brief Default constructor.
     */
    WayPoint() = default;

    /**
     * @brief Construct a waypoint using Euler orientation.
     */
    WayPoint(double x, double y, double curvature, double lat, double lon, double alt, double vel,
             EulerAngles euler_orientation);

    /**
     * @brief Construct a waypoint using quaternion orientation.
     */
    WayPoint(double x, double y, double curvature, double lat, double lon, double alt, double vel,
             Quaternions quaternion_orientation);

    /**
     * @brief Serialize waypoint into a byte buffer.
     *
     * @return Serialized data
     */
    std::vector<uint8_t> serialize() const;

    /**
     * @brief Deserialize waypoint from a byte buffer.
     *
     * @param data Serialized data
     */
    void deserialize(const std::vector<uint8_t>& data);

    double m_x{};          ///< X position (meters)
    double m_y{};          ///< Y position (meters)
    double m_z{};          ///< Z position (meters)
    double m_curvature{};  ///< Path curvature
    double m_lat{};        ///< Latitude (degrees)
    double m_lon{};        ///< Longitude (degrees)
    double m_alt{};        ///< Altitude (meters)
    double m_vel{};        ///< Desired velocity (m/s)

    double m_first_x_derivative{};   ///< First derivative of x
    double m_second_x_derivative{};  ///< Second derivative of x
    double m_first_y_derivative{};   ///< First derivative of y
    double m_second_y_derivative{};  ///< Second derivative of y

    EulerAngles m_euler_orientation;       ///< Orientation in Euler angles
    Quaternions m_quaternion_orientation;  ///< Orientation as quaternion
};

/**
 * @brief A sequence of waypoints representing a trajectory.
 */
class Trajectory
{
   public:
    /**
     * @brief Serialize trajectory into a byte buffer.
     *
     * @return Serialized data
     */
    std::vector<uint8_t> serialize() const;

    /**
     * @brief Deserialize trajectory from a byte buffer.
     *
     * @param data Serialized data
     */
    void deserialize(const std::vector<uint8_t>& data);

    std::vector<WayPoint> m_trajectory;  ///< Ordered list of waypoints
    double m_total_length{0.0};          ///< Total trajectory length (meters)
};

/**
 * @brief Current state of the vehicle.
 */
class VehicleState
{
   public:
    /**
     * @brief Default constructor.
     */
    VehicleState() = default;

    /**
     * @brief Construct vehicle state using Euler orientation.
     */
    VehicleState(double pose_x, double pose_y, double pose_z, double geo_lat, double geo_lon,
                 double geo_alt, EulerAngles euler_orientation);

    /**
     * @brief Construct vehicle state using quaternion orientation.
     */
    VehicleState(double pose_x, double pose_y, double pose_z, double geo_lat, double geo_lon,
                 double geo_alt, Quaternions quat_orientation);

    double m_pose_x{};  ///< X position (meters)
    double m_pose_y{};  ///< Y position (meters)
    double m_pose_z{};  ///< Z position (meters)
    double m_lat{};     ///< Latitude (degrees)
    double m_lon{};     ///< Longitude (degrees)
    double m_alt{};     ///< Altitude (meters)

    double m_current_steering_angle{};  ///< Current steering angle (radians)
    double m_velocity{};                ///< Current velocity (m/s)
    double m_acceleration{};            ///< Current acceleration (m/s^2)

    EulerAngles m_euler_orientation;  ///< Orientation in Euler angles
    Quaternions m_quat_orientation;   ///< Orientation as quaternion
};

/**
 * @brief Generic pose representation.
 */
class Pose
{
   public:
    double m_x{};  ///< X position (meters)
    double m_y{};  ///< Y position (meters)
    double m_z{};  ///< Z position (meters)

    Quaternions m_quat_orientation;   ///< Quaternion orientation
    EulerAngles m_euler_orientation;  ///< Euler orientation
};

/**
 * @brief Metadata associated with an occupancy grid map.
 */
class OGMMetaData
{
   public:
    double m_resolution{};    ///< Grid resolution (meters per cell)
    unsigned int m_width{};   ///< Grid width (cells)
    unsigned int m_height{};  ///< Grid height (cells)
    Pose m_origin;            ///< Origin of the map in world coordinates
};

/**
 * @brief Occupancy Grid Map (OGM).
 */
class OGM
{
   public:
    OGMMetaData m_meta_data;            ///< Map metadata
    std::vector<unsigned char> m_data;  ///< Occupancy data
};

/**
 * @brief Static vehicle parameters.
 */
class VehicleInfo
{
   public:
    double m_lr{};                  ///< Distance from CG to rear axle
    double m_lf{};                  ///< Distance from CG to front axle
    double m_vehicle_width{};       ///< Vehicle width (meters)
    double m_vehicle_length{};      ///< Vehicle length (meters)
    double m_wheel_radius{};        ///< Wheel radius (meters)
    double m_max_steering_angle{};  ///< Maximum steering angle (radians)
    double m_max_steering_rate{};   ///< Maximum steering rate (radians/s)
};

/**
 * @brief Lateral control commands.
 */
class LateralCommands
{
   public:
    double m_steering_angle{};  ///< Desired steering angle (radians)
    double m_steering_rate{};   ///< Desired steering rate (radians/s)
};

/**
 * @brief Longitudinal control commands.
 */
class LongitudinalCommands
{
   public:
    double m_throttle{};      ///< Throttle command
    double m_brake{};         ///< Brake command
    double m_speed{};         ///< Desired speed (m/s)
    double m_acceleration{};  ///< Desired acceleration (m/s^2)
};

/**
 * @brief Combined longitudinal and lateral control commands.
 */
class ControlCommands
{
   public:
    LongitudinalCommands m_longitudinal_commands;  ///< Longitudinal commands
    LateralCommands m_lateral_commands;            ///< Lateral commands
};

}  // namespace interfaces
}  // namespace navigation
