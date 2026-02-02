#pragma once

#include <cmath>
#include <iostream>
#include <queue>
#include <vector>

#include "navigation_interfaces/navigation_interfaces.hpp"

namespace navigation
{
namespace exploration
{

/**
 * @brief Axis-aligned bounding box used to constrain exploration.
 */
struct BoundingBox
{
    double x_min;  ///< Minimum x-coordinate (meters)
    double y_min;  ///< Minimum y-coordinate (meters)
    double x_max;  ///< Maximum x-coordinate (meters)
    double y_max;  ///< Maximum y-coordinate (meters)

    /**
     * @brief Check whether a point lies inside the bounding box.
     *
     * @param x X-coordinate of the point
     * @param y Y-coordinate of the point
     * @return True if the point is inside the box (inclusive), false otherwise
     */
    bool contains(double x, double y) const
    {
        return x >= x_min && x <= x_max && y >= y_min && y <= y_max;
    }
};

/**
 * @brief Frontier-based exploration planner operating on an occupancy grid map.
 *
 * This class detects frontier cells (boundaries between known free space and
 * unknown space), clusters them, evaluates candidate exploration targets, and
 * computes a navigation goal for autonomous exploration.
 */
class FrontierExploration
{
   public:
    /**
     * @brief Default constructor.
     */
    FrontierExploration() = default;

    /**
     * @brief Set the occupancy grid map used for exploration.
     *
     * @param ogm Occupancy grid map
     */
    void set_ogm(const interfaces::OGM& ogm);

    /**
     * @brief Set the current vehicle state.
     *
     * @param curr_state Current vehicle pose and motion state
     */
    void set_vehicle_state(const interfaces::VehicleState& curr_state);

    /**
     * @brief Restrict exploration to a bounded search area.
     *
     * @param box Bounding box defining the search region
     */
    void set_search_area(const BoundingBox& box);

    /**
     * @brief Compute the next exploration goal.
     *
     * The goal is selected from the best frontier cluster according to distance,
     * clearance, steering feasibility, and expected information gain.
     *
     * @return Target pose for exploration
     */
    interfaces::Pose compute_exploration_goal();

   private:
    /**
     * @brief Detect frontier cells in the occupancy grid.
     *
     * @return Indices of frontier cells
     */
    std::vector<int> detect_frontiers();

    /**
     * @brief Cluster detected frontier cells into contiguous groups.
     *
     * @param frontiers List of frontier cell indices
     * @return Vector of frontier clusters
     */
    std::vector<std::vector<int>> cluster_frontiers(const std::vector<int>& frontiers);

    /**
     * @brief Select the best frontier cluster for exploration.
     *
     * @param clusters Frontier clusters
     * @return Chosen cluster
     */
    std::vector<int> select_best_cluster(const std::vector<std::vector<int>>& clusters);

    /**
     * @brief Compute the geometric center of a frontier cluster.
     *
     * @param cluster Frontier cluster
     * @return Center coordinates (x, y) in map frame
     */
    std::pair<double, double> compute_cluster_center(const std::vector<int>& cluster);

    /**
     * @brief Check if a cell has at least one unknown neighboring cell.
     *
     * @param x Cell x-index
     * @param y Cell y-index
     * @return True if an unknown neighbor exists
     */
    bool has_unknown_neighbor(int x, int y);

    /**
     * @brief Validate whether a frontier cell is suitable for exploration.
     *
     * @param idx Cell index
     * @return True if the frontier passes all validity checks
     */
    bool is_frontier_valid(int idx);

    /**
     * @brief Check if a frontier cell has sufficient free width around it.
     *
     * @param x Cell x-index
     * @param y Cell y-index
     * @return True if sufficient width is available
     */
    bool has_sufficient_width(int x, int y);

    /**
     * @brief Check obstacle clearance in grid coordinates.
     *
     * @param x Cell x-index
     * @param y Cell y-index
     * @return True if clearance constraints are satisfied
     */
    bool has_obstacle_clearance(int x, int y);

    /**
     * @brief Estimate the amount of unknown area associated with a cluster.
     *
     * @param cluster Frontier cluster
     * @return Estimated unknown area score
     */
    double estimate_unknown_area(const std::vector<int>& cluster);

    /**
     * @brief Compute the distance from the vehicle to a frontier cluster.
     *
     * @param cluster Frontier cluster
     * @return Distance in meters
     */
    double cluster_distance(const std::vector<int>& cluster);

    /**
     * @brief Normalize an angle to the range [-pi, pi].
     *
     * @param a Angle in radians
     * @return Normalized angle
     */
    double normalize_angle(double a);

    /**
     * @brief Check obstacle clearance in metric space.
     *
     * @param x Cell x-index
     * @param y Cell y-index
     * @return True if metric clearance is sufficient
     */
    bool has_metric_obstacle_clearance(int x, int y);

    /**
     * @brief Count unknown cells within a given radius.
     *
     * @param x Cell x-index
     * @param y Cell y-index
     * @param radius Radius in meters
     * @return Number of unknown cells
     */
    int count_unknown_cells(int x, int y, double radius);

    /// Occupancy grid map
    interfaces::OGM m_ogm;

    /// Current vehicle state
    interfaces::VehicleState m_vehicle_state;

    /// Maximum allowed steering angle (radians)
    static constexpr double MAX_STEERING_ANGLE = 0.75;

    /// Minimum distance to a valid frontier (meters)
    static constexpr double MIN_FRONTIER_DISTANCE = 5.0;

    /// Maximum distance to a valid frontier (meters)
    static constexpr double MAX_FRONTIER_DISTANCE = 100.0;

    /// Required obstacle clearance (meters)
    static constexpr double OBSTACLE_CLEARANCE = 3.0;

    /// Field-of-view angle considered for exploration (radians)
    static constexpr double FOV_ANGLE = 2 * M_PI;

    /// Occupancy grid value representing unknown space
    static constexpr unsigned char UNKNOWN = 255;

    /// Occupancy grid value representing free space
    static constexpr unsigned char FREE = 0;

    /// Occupancy grid value representing occupied space
    static constexpr unsigned char OCCUPIED = 100;

    /// Minimum number of unknown cells required for a valid frontier
    static constexpr int MIN_UNKNOWN_CELLS = 5;

    /// Search area bounding box
    BoundingBox m_search_area;

    /// Whether a search area constraint is active
    bool m_use_search_area{false};
};

}  // namespace exploration
}  // namespace navigation
