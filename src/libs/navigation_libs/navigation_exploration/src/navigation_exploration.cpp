#include "navigation_exploration/navigation_exploration.hpp"

namespace navigation
{
namespace exploration
{

/**
 * @brief Minimum metric distance to obstacles for safe exploration goals.
 */
constexpr double SAFE_DISTANCE = 3.0;  // meters

/**
 * @brief Compute the next exploration goal pose.
 *
 * The method detects frontier cells, clusters them, evaluates clusters based on
 * distance and expected information gain, and returns the center of the best
 * cluster as a navigation goal.
 *
 * @return Exploration goal pose in the map frame
 */
interfaces::Pose FrontierExploration::compute_exploration_goal()
{
    interfaces::Pose goal_pose;

    std::vector<int> frontiers = detect_frontiers();
    if (frontiers.empty()) return goal_pose;

    std::vector<std::vector<int>> clusters = cluster_frontiers(frontiers);
    if (clusters.empty()) return goal_pose;

    std::vector<int> best_cluster = select_best_cluster(clusters);
    if (best_cluster.empty()) return goal_pose;

    auto [cx, cy] = compute_cluster_center(best_cluster);

    goal_pose.m_x = cx;
    goal_pose.m_y = cy;
    goal_pose.m_z = 0.0;
    goal_pose.m_quat_orientation.m_w = 1.0;
    goal_pose.m_quat_orientation.m_x = 0.0;
    goal_pose.m_quat_orientation.m_y = 0.0;
    goal_pose.m_quat_orientation.m_z = 0.0;

    return goal_pose;
}

/**
 * @brief Set the occupancy grid map.
 *
 * @param ogm Occupancy grid map
 */
void FrontierExploration::set_ogm(const interfaces::OGM& ogm)
{
    m_ogm = ogm;
}

/**
 * @brief Set the current vehicle state.
 *
 * @param curr_state Vehicle pose and orientation
 */
void FrontierExploration::set_vehicle_state(const interfaces::VehicleState& curr_state)
{
    m_vehicle_state = curr_state;
}

/**
 * @brief Detect all valid frontier cells in the occupancy grid.
 *
 * A frontier cell is defined as a free cell adjacent to at least one unknown cell
 * that satisfies distance, steering, field-of-view, clearance, and optional
 * search-area constraints.
 *
 * @return Vector of frontier cell indices
 */
std::vector<int> FrontierExploration::detect_frontiers()
{
    std::vector<int> frontiers;

    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& height = m_ogm.m_meta_data.m_height;
    const auto& resolution = m_ogm.m_meta_data.m_resolution;
    const auto& origin_x = m_ogm.m_meta_data.m_origin.m_x;
    const auto& origin_y = m_ogm.m_meta_data.m_origin.m_y;

    for (unsigned int y = 1; y < height - 1; ++y)
    {
        for (unsigned int x = 1; x < width - 1; ++x)
        {
            int idx = y * width + x;
            if (m_ogm.m_data[idx] != FREE) continue;
            if (!has_unknown_neighbor(x, y)) continue;
            if (!is_frontier_valid(idx)) continue;

            double fx = origin_x + (x + 0.5) * resolution;
            double fy = origin_y + (y + 0.5) * resolution;

            if (m_use_search_area && !m_search_area.contains(fx, fy)) continue;

            double dx = fx - m_vehicle_state.m_pose_x;
            double dy = fy - m_vehicle_state.m_pose_y;

            double angle = std::atan2(dy, dx);
            double diff = normalize_angle(angle - m_vehicle_state.m_euler_orientation.m_yaw);

            if (std::fabs(diff) > FOV_ANGLE) continue;

            frontiers.push_back(idx);
        }
    }
    return frontiers;
}

/**
 * @brief Cluster frontier cells into connected components.
 *
 * Uses a breadth-first search to group neighboring frontier cells into clusters.
 *
 * @param frontiers List of frontier cell indices
 * @return Vector of frontier clusters
 */
std::vector<std::vector<int>> FrontierExploration::cluster_frontiers(
    const std::vector<int>& frontiers)
{
    std::vector<std::vector<int>> clusters;
    std::vector<bool> visited(m_ogm.m_data.size(), false);

    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& height = m_ogm.m_meta_data.m_height;

    for (int start : frontiers)
    {
        if (visited[start]) continue;

        std::vector<int> cluster;
        std::queue<int> q;
        q.push(start);
        visited[start] = true;

        while (!q.empty())
        {
            int idx = q.front();
            q.pop();
            cluster.push_back(idx);

            int x = idx % width;
            int y = idx / width;

            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    int nx = x + dx;
                    int ny = y + dy;
                    if (nx < 0 || ny < 0 || nx >= (int) width || ny >= (int) height) continue;

                    int nidx = ny * width + nx;
                    if (visited[nidx]) continue;

                    if (m_ogm.m_data[nidx] == FREE && has_unknown_neighbor(nx, ny) &&
                        is_frontier_valid(nidx))
                    {
                        visited[nidx] = true;
                        q.push(nidx);
                    }
                }
            }
        }

        if (!cluster.empty()) clusters.push_back(cluster);
    }

    return clusters;
}

/**
 * @brief Count unknown cells within a given metric radius around a cell.
 *
 * @param x Cell x-index
 * @param y Cell y-index
 * @param radius Radius in meters
 * @return Number of unknown cells
 */
int FrontierExploration::count_unknown_cells(int x, int y, double radius)
{
    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& height = m_ogm.m_meta_data.m_height;
    const auto& resolution = m_ogm.m_meta_data.m_resolution;

    int cell_radius = static_cast<int>(std::ceil(radius / resolution));
    int count = 0;

    for (int dy = -cell_radius; dy <= cell_radius; ++dy)
    {
        for (int dx = -cell_radius; dx <= cell_radius; ++dx)
        {
            int nx = x + dx;
            int ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= (int) width || ny >= (int) height) continue;

            if (m_ogm.m_data[ny * width + nx] == UNKNOWN) count++;
        }
    }

    return count;
}

/**
 * @brief Select the best frontier cluster for exploration.
 *
 * Clusters are filtered by minimum unknown area and scored primarily based
 * on distance to the vehicle.
 *
 * @param clusters Frontier clusters
 * @return Selected frontier cluster
 */
std::vector<int> FrontierExploration::select_best_cluster(
    const std::vector<std::vector<int>>& clusters)
{
    double best_score = -1e9;
    std::vector<int> best_cluster;

    for (const auto& cluster : clusters)
    {
        auto [cx, cy] = compute_cluster_center(cluster);

        int width = m_ogm.m_meta_data.m_width;
        int origin_x = m_ogm.m_meta_data.m_origin.m_x;
        int origin_y = m_ogm.m_meta_data.m_origin.m_y;
        double resolution = m_ogm.m_meta_data.m_resolution;

        int cell_x = static_cast<int>((cx - origin_x) / resolution);
        int cell_y = static_cast<int>((cy - origin_y) / resolution);

        int unknown_count = count_unknown_cells(cell_x, cell_y, SAFE_DISTANCE);
        if (unknown_count < MIN_UNKNOWN_CELLS) continue;

        double dist = cluster_distance(cluster);
        double score = -dist;

        if (score > best_score)
        {
            best_score = score;
            best_cluster = cluster;
        }
    }
    return best_cluster;
}

/**
 * @brief Compute the geometric center of a frontier cluster.
 *
 * @param cluster Frontier cluster
 * @return Center coordinates (x, y) in map frame
 */
std::pair<double, double> FrontierExploration::compute_cluster_center(
    const std::vector<int>& cluster)
{
    double cx = 0.0, cy = 0.0;

    const auto& resolution = m_ogm.m_meta_data.m_resolution;
    const auto& origin_x = m_ogm.m_meta_data.m_origin.m_x;
    const auto& origin_y = m_ogm.m_meta_data.m_origin.m_y;
    const auto& width = m_ogm.m_meta_data.m_width;

    for (int idx : cluster)
    {
        int x = idx % width;
        int y = idx / width;
        cx += origin_x + (x + 0.5) * resolution;
        cy += origin_y + (y + 0.5) * resolution;
    }

    cx /= cluster.size();
    cy /= cluster.size();

    return {cx, cy};
}

/**
 * @brief Check whether a cell has an adjacent unknown cell.
 *
 * @param x Cell x-index
 * @param y Cell y-index
 * @return True if at least one unknown neighbor exists
 */
bool FrontierExploration::has_unknown_neighbor(int x, int y)
{
    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& height = m_ogm.m_meta_data.m_height;

    for (int dy = -1; dy <= 1; ++dy)
    {
        for (int dx = -1; dx <= 1; ++dx)
        {
            int nx = x + dx;
            int ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= (int) width || ny >= (int) height) continue;

            if (m_ogm.m_data[ny * width + nx] == UNKNOWN) return true;
        }
    }
    return false;
}

/**
 * @brief Validate a frontier cell based on geometric and safety constraints.
 *
 * @param idx Cell index
 * @return True if the frontier is valid
 */
bool FrontierExploration::is_frontier_valid(int idx)
{
    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& resolution = m_ogm.m_meta_data.m_resolution;
    const auto& origin_x = m_ogm.m_meta_data.m_origin.m_x;
    const auto& origin_y = m_ogm.m_meta_data.m_origin.m_y;

    int x = idx % width;
    int y = idx / width;

    double fx = origin_x + (x + 0.5) * resolution;
    double fy = origin_y + (y + 0.5) * resolution;

    double dx = fx - m_vehicle_state.m_pose_x;
    double dy = fy - m_vehicle_state.m_pose_y;
    double dist = std::hypot(dx, dy);

    if (dist < MIN_FRONTIER_DISTANCE || dist > MAX_FRONTIER_DISTANCE) return false;

    double angle = std::atan2(dy, dx);
    double diff = normalize_angle(angle - m_vehicle_state.m_euler_orientation.m_yaw);

    if (std::fabs(diff) > MAX_STEERING_ANGLE) return false;
    if (std::fabs(diff) > FOV_ANGLE) return false;

    if (!has_metric_obstacle_clearance(x, y)) return false;

    return true;
}

/**
 * @brief Check metric obstacle clearance around a cell.
 *
 * @param x Cell x-index
 * @param y Cell y-index
 * @return True if clearance requirements are satisfied
 */
bool FrontierExploration::has_metric_obstacle_clearance(int x, int y)
{
    const auto& resolution = m_ogm.m_meta_data.m_resolution;
    const auto& width = m_ogm.m_meta_data.m_width;
    const auto& height = m_ogm.m_meta_data.m_height;

    int radius = static_cast<int>(std::ceil(SAFE_DISTANCE / resolution));

    for (int dy = -radius; dy <= radius; ++dy)
    {
        for (int dx = -radius; dx <= radius; ++dx)
        {
            int nx = x + dx;
            int ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= (int) width || ny >= (int) height) continue;

            int idx = ny * width + nx;

            if (m_ogm.m_data[idx] == OCCUPIED)
            {
                double d = std::hypot(dx * resolution, dy * resolution);
                if (d < SAFE_DISTANCE) return false;
            }
        }
    }
    return true;
}

/**
 * @brief Compute the distance from the vehicle to a frontier cluster.
 *
 * @param cluster Frontier cluster
 * @return Distance in meters
 */
double FrontierExploration::cluster_distance(const std::vector<int>& cluster)
{
    auto [cx, cy] = compute_cluster_center(cluster);
    return std::hypot(cx - m_vehicle_state.m_pose_x, cy - m_vehicle_state.m_pose_y);
}

/**
 * @brief Normalize an angle to the range [-pi, pi].
 *
 * @param a Angle in radians
 * @return Normalized angle
 */
double FrontierExploration::normalize_angle(double a)
{
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

/**
 * @brief Enable and set a bounded exploration area.
 *
 * @param box Bounding box defining the search region
 */
void FrontierExploration::set_search_area(const BoundingBox& box)
{
    m_search_area = box;
    m_use_search_area = true;
}

}  // namespace exploration
}  // namespace navigation
