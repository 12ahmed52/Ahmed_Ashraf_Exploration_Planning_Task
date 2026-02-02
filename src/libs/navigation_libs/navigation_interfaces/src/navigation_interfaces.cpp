#include "navigation_interfaces/navigation_interfaces.hpp"

namespace navigation
{
namespace interfaces
{

/**
 * @brief Construct Euler angles from roll, pitch, and yaw.
 *
 * @param roll Roll angle (radians)
 * @param pitch Pitch angle (radians)
 * @param yaw Yaw angle (radians)
 */
EulerAngles::EulerAngles(double roll, double pitch, double yaw)
    : m_roll(roll), m_pitch(pitch), m_yaw(yaw)
{
}

/**
 * @brief Serialize Euler angles into a binary byte buffer.
 *
 * The data is written in the order: roll, pitch, yaw.
 *
 * @return Serialized byte buffer
 */
std::vector<uint8_t> EulerAngles::serialize() const
{
    std::ostringstream oss(std::ios::binary);
    oss.write(reinterpret_cast<const char*>(&m_roll), sizeof(m_roll));
    oss.write(reinterpret_cast<const char*>(&m_pitch), sizeof(m_pitch));
    oss.write(reinterpret_cast<const char*>(&m_yaw), sizeof(m_yaw));
    const std::string& str = oss.str();
    return std::vector<uint8_t>(str.begin(), str.end());
}

/**
 * @brief Deserialize Euler angles from a binary byte buffer.
 *
 * The data is expected to be in the order: roll, pitch, yaw.
 *
 * @param data Serialized byte buffer
 */
void EulerAngles::deserialize(const std::vector<uint8_t>& data)
{
    std::istringstream iss(std::string(data.begin(), data.end()), std::ios::binary);
    iss.read(reinterpret_cast<char*>(&m_roll), sizeof(m_roll));
    iss.read(reinterpret_cast<char*>(&m_pitch), sizeof(m_pitch));
    iss.read(reinterpret_cast<char*>(&m_yaw), sizeof(m_yaw));
}

/**
 * @brief Construct quaternion orientation.
 *
 * @param x X component
 * @param y Y component
 * @param z Z component
 * @param w W component
 */
Quaternions::Quaternions(double x, double y, double z, double w) : m_x(x), m_y(y), m_z(z), m_w(w) {}

/**
 * @brief Serialize quaternion into a binary byte buffer.
 *
 * The data is written in the order: x, y, z, w.
 *
 * @return Serialized byte buffer
 */
std::vector<uint8_t> Quaternions::serialize() const
{
    std::ostringstream oss(std::ios::binary);
    oss.write(reinterpret_cast<const char*>(&m_x), sizeof(m_x));
    oss.write(reinterpret_cast<const char*>(&m_y), sizeof(m_y));
    oss.write(reinterpret_cast<const char*>(&m_z), sizeof(m_z));
    oss.write(reinterpret_cast<const char*>(&m_w), sizeof(m_w));
    const std::string& str = oss.str();
    return std::vector<uint8_t>(str.begin(), str.end());
}

/**
 * @brief Deserialize quaternion from a binary byte buffer.
 *
 * The data is expected to be in the order: x, y, z, w.
 *
 * @param data Serialized byte buffer
 */
void Quaternions::deserialize(const std::vector<uint8_t>& data)
{
    std::istringstream iss(std::string(data.begin(), data.end()), std::ios::binary);
    iss.read(reinterpret_cast<char*>(&m_x), sizeof(m_x));
    iss.read(reinterpret_cast<char*>(&m_y), sizeof(m_y));
    iss.read(reinterpret_cast<char*>(&m_z), sizeof(m_z));
    iss.read(reinterpret_cast<char*>(&m_w), sizeof(m_w));
}

/**
 * @brief Construct a waypoint using Euler angle orientation.
 *
 * @note Quaternion orientation should be derived externally if required.
 */
WayPoint::WayPoint(double x, double y, double curvature, double lat, double lon, double alt,
                   double vel, EulerAngles euler_orientation)
    : m_x(x),
      m_y(y),
      m_curvature(curvature),
      m_lat(lat),
      m_lon(lon),
      m_alt(alt),
      m_vel(vel),
      m_euler_orientation(euler_orientation)
{
    // Quaternion orientation can be derived using common utilities
}

/**
 * @brief Construct a waypoint using quaternion orientation.
 *
 * @note Euler orientation should be derived externally if required.
 */
WayPoint::WayPoint(double x, double y, double curvature, double lat, double lon, double alt,
                   double vel, Quaternions quaternion_orientation)
    : m_x(x),
      m_y(y),
      m_curvature(curvature),
      m_lat(lat),
      m_lon(lon),
      m_alt(alt),
      m_vel(vel),
      m_quaternion_orientation(quaternion_orientation)
{
    // Euler orientation can be derived using common utilities
}

/**
 * @brief Serialize waypoint into a binary byte buffer.
 *
 * Includes position, curvature, geographic coordinates, velocity,
 * and both Euler and quaternion orientations.
 *
 * @return Serialized byte buffer
 */
std::vector<uint8_t> WayPoint::serialize() const
{
    std::ostringstream oss(std::ios::binary);
    oss.write(reinterpret_cast<const char*>(&m_x), sizeof(m_x));
    oss.write(reinterpret_cast<const char*>(&m_y), sizeof(m_y));
    oss.write(reinterpret_cast<const char*>(&m_z), sizeof(m_z));
    oss.write(reinterpret_cast<const char*>(&m_curvature), sizeof(m_curvature));
    oss.write(reinterpret_cast<const char*>(&m_lat), sizeof(m_lat));
    oss.write(reinterpret_cast<const char*>(&m_lon), sizeof(m_lon));
    oss.write(reinterpret_cast<const char*>(&m_alt), sizeof(m_alt));
    oss.write(reinterpret_cast<const char*>(&m_vel), sizeof(m_vel));

    // Serialize Euler orientation
    auto euler_data = m_euler_orientation.serialize();
    size_t euler_size = euler_data.size();
    oss.write(reinterpret_cast<const char*>(&euler_size), sizeof(euler_size));
    oss.write(reinterpret_cast<const char*>(euler_data.data()), euler_size);

    // Serialize quaternion orientation
    auto quat_data = m_quaternion_orientation.serialize();
    size_t quat_size = quat_data.size();
    oss.write(reinterpret_cast<const char*>(&quat_size), sizeof(quat_size));
    oss.write(reinterpret_cast<const char*>(quat_data.data()), quat_size);

    std::string tmp = oss.str();
    return std::vector<uint8_t>(tmp.begin(), tmp.end());
}

/**
 * @brief Deserialize waypoint from a binary byte buffer.
 *
 * @param data Serialized waypoint data
 */
void WayPoint::deserialize(const std::vector<uint8_t>& data)
{
    std::istringstream iss(std::string(data.begin(), data.end()), std::ios::binary);
    iss.read(reinterpret_cast<char*>(&m_x), sizeof(m_x));
    iss.read(reinterpret_cast<char*>(&m_y), sizeof(m_y));
    iss.read(reinterpret_cast<char*>(&m_z), sizeof(m_z));
    iss.read(reinterpret_cast<char*>(&m_curvature), sizeof(m_curvature));
    iss.read(reinterpret_cast<char*>(&m_lat), sizeof(m_lat));
    iss.read(reinterpret_cast<char*>(&m_lon), sizeof(m_lon));
    iss.read(reinterpret_cast<char*>(&m_alt), sizeof(m_alt));
    iss.read(reinterpret_cast<char*>(&m_vel), sizeof(m_vel));

    // Deserialize Euler orientation
    size_t euler_size;
    iss.read(reinterpret_cast<char*>(&euler_size), sizeof(euler_size));
    std::vector<uint8_t> euler_data(euler_size);
    iss.read(reinterpret_cast<char*>(euler_data.data()), euler_size);
    m_euler_orientation.deserialize(euler_data);

    // Deserialize quaternion orientation
    size_t quat_size;
    iss.read(reinterpret_cast<char*>(&quat_size), sizeof(quat_size));
    std::vector<uint8_t> quat_data(quat_size);
    iss.read(reinterpret_cast<char*>(quat_data.data()), quat_size);
    m_quaternion_orientation.deserialize(quat_data);
}

/**
 * @brief Serialize a trajectory into a binary byte buffer.
 *
 * Waypoints are serialized sequentially with size prefixes.
 *
 * @return Serialized trajectory data
 */
std::vector<uint8_t> Trajectory::serialize() const
{
    std::ostringstream oss(std::ios::binary);

    size_t size = m_trajectory.size();
    oss.write(reinterpret_cast<const char*>(&size), sizeof(size));

    for (const auto& waypoint : m_trajectory)
    {
        auto wp_data = waypoint.serialize();
        size_t wp_size = wp_data.size();
        oss.write(reinterpret_cast<const char*>(&wp_size), sizeof(wp_size));
        oss.write(reinterpret_cast<const char*>(wp_data.data()), wp_size);
    }

    std::string tmp = oss.str();
    return std::vector<uint8_t>(tmp.begin(), tmp.end());
}

/**
 * @brief Deserialize a trajectory from a binary byte buffer.
 *
 * @param data Serialized trajectory data
 */
void Trajectory::deserialize(const std::vector<uint8_t>& data)
{
    std::istringstream iss(std::string(data.begin(), data.end()), std::ios::binary);
    size_t size;
    iss.read(reinterpret_cast<char*>(&size), sizeof(size));
    m_trajectory.resize(size);

    for (size_t i = 0; i < size; ++i)
    {
        size_t wp_size;
        iss.read(reinterpret_cast<char*>(&wp_size), sizeof(wp_size));

        std::vector<uint8_t> wp_data(wp_size);
        iss.read(reinterpret_cast<char*>(wp_data.data()), wp_size);
        m_trajectory[i].deserialize(wp_data);
    }
}

/**
 * @brief Construct vehicle state using Euler orientation.
 *
 * @note Quaternion orientation should be derived externally if required.
 */
VehicleState::VehicleState(double pose_x, double pose_y, double pose_z, double geo_lat,
                           double geo_lon, double geo_alt, EulerAngles euler_orientation)
    : m_pose_x(pose_x),
      m_pose_y(pose_y),
      m_pose_z(pose_z),
      m_lat(geo_lat),
      m_lon(geo_lon),
      m_alt(geo_alt),
      m_euler_orientation(euler_orientation)
{
}

/**
 * @brief Construct vehicle state using quaternion orientation.
 *
 * @note Euler orientation should be derived externally if required.
 */
VehicleState::VehicleState(double pose_x, double pose_y, double pose_z, double geo_lat,
                           double geo_lon, double geo_alt, Quaternions quat_orientation)
    : m_pose_x(pose_x),
      m_pose_y(pose_y),
      m_pose_z(pose_z),
      m_lat(geo_lat),
      m_lon(geo_lon),
      m_alt(geo_alt),
      m_quat_orientation(quat_orientation)
{
}

}  // namespace interfaces
}  // namespace navigation
