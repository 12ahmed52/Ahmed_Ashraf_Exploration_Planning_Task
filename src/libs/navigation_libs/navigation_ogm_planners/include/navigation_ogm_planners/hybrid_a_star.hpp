#pragma once

#include <map>
#include <memory>

#include "navigation_ogm_planners/dubins.hpp"
#include "navigation_ogm_planners/planner_base.hpp"
#include "navigation_ogm_planners/rs_path.hpp"
#include "navigation_ogm_planners/state_node.hpp"
#include "navigation_ogm_planners/timer.hpp"
#include "navigation_ogm_planners/types.hpp"

namespace navigation
{
namespace ogm_planners
{

/**
 * @brief Hybrid A* planner for local trajectory generation in occupancy grid maps.
 *
 * Implements a combination of discrete A* search in (x, y, theta) state space with
 * continuous analytic expansions using Reeds-Shepp or Dubins paths for path smoothing.
 */
class HybridAStar : public OGMPlannerBase
{
   public:
    /**
     * @brief Construct a new HybridAStar planner.
     *
     * @param steering_angle Maximum steering angle of the vehicle [rad]
     * @param steering_angle_discrete_num Number of discrete steering steps
     * @param segment_length Vehicle motion segment length per step
     * @param segment_length_discrete_num Number of segment length discretizations
     * @param wheel_base Vehicle wheel base [m]
     * @param steering_penalty Penalty for steering changes
     * @param reversing_penalty Penalty for reversing motion
     * @param steering_change_penalty Penalty for rapid steering changes
     * @param shot_distance Maximum distance for analytic expansions
     * @param grid_size_phi Number of discrete orientation bins (default 72)
     */
    HybridAStar(double steering_angle, int steering_angle_discrete_num, double segment_length,
                int segment_length_discrete_num, double wheel_base, double steering_penalty,
                double reversing_penalty, double steering_change_penalty, double shot_distance,
                int grid_size_phi = 72);

    ~HybridAStar() override;

    /**
     * @brief Set the start pose of the vehicle.
     * @param start Vehicle start pose
     */
    void set_start_state(const interfaces::Pose& start) override;

    /**
     * @brief Set the goal pose of the vehicle.
     * @param end Vehicle goal pose
     */
    void set_goal_state(const interfaces::Pose& end) override;

    /**
     * @brief Plan a trajectory from start to goal.
     * @param local_trajectory Output planned trajectory
     * @return true if a valid path is found, false otherwise
     */
    bool plan(interfaces::Trajectory& local_trajectory) override;

    /**
     * @brief Set the occupancy grid map (OGM) for planning.
     * @param ogm Occupancy grid map
     */
    void set_ogm(const interfaces::OGM& ogm) override;

   private:
    /** @brief Initialize grid and map parameters. */
    void Init(double x_lower, double x_upper, double y_lower, double y_upper,
              double state_grid_resolution, double map_grid_resolution = 0.1);

    /** @brief Perform the core Hybrid A* search. */
    bool Search(const Vec3d& start_state, const Vec3d& goal_state);

    /** @brief Retrieve all visited tree nodes for visualization. */
    VectorVec4d GetSearchedTree();

    /** @brief Get the final planned path as a series of waypoints. */
    VectorVec3d GetPath() const;

    [[maybe_unused]] int GetVisitedNodesNumber() const
    {
        return visited_node_number_;
    }

    [[maybe_unused]] double GetPathLength() const;

    [[maybe_unused]] Vec2d CoordinateRounding(const Vec2d& pt) const;

    /** @brief Convert continuous coordinates to discrete map indices. */
    Vec2i Coordinate2MapGridIndex(const Vec2d& pt) const;

    /** @brief Set a map cell as occupied. */
    void SetObstacle(double pt_x, double pt_y);
    void SetObstacle(unsigned int x, unsigned int y);

    /** @brief Set a map cell as free. */
    void SetFree(unsigned int x, unsigned int y);

    /** @brief Set vehicle shape for collision checking. */
    void SetVehicleShape(double length, double width, double rear_axle_dist);

    /** @brief Reset all internal data structures. */
    void Reset();

    /** @brief Check if a map cell has an obstacle. */
    inline bool HasObstacle(int grid_index_x, int grid_index_y) const;
    inline bool HasObstacle(const Vec2i& grid_index) const;

    /** @brief Check for collisions along a state [x, y, theta]. */
    bool CheckCollision(const double& x, const double& y, const double& theta);

    /** @brief Check if a straight line between two points is free of obstacles. */
    inline bool LineCheck(double x0, double y0, double x1, double y1);

    /** @brief Attempt analytic expansion using RS/Dubins paths. */
    bool AnalyticExpansions(const StateNode::Ptr& current_node_ptr,
                            const StateNode::Ptr& goal_node_ptr, double& length);

    /** @brief Compute cost-to-come (G) for neighbor node. */
    inline double ComputeG(const StateNode::Ptr& current_node_ptr,
                           const StateNode::Ptr& neighbor_node_ptr) const;

    /** @brief Compute heuristic cost-to-go (H) to goal. */
    inline double ComputeH(const StateNode::Ptr& current_node_ptr,
                           const StateNode::Ptr& terminal_node_ptr);

    /** @brief Convert continuous state to discrete grid indices. */
    inline Vec3i State2Index(const Vec3d& state) const;

    /** @brief Convert discrete grid index to continuous coordinates. */
    inline Vec2d MapGridIndex2Coordinate(const Vec2i& grid_index) const;

    /** @brief Generate neighbor nodes for Hybrid A* expansion. */
    void GetNeighborNodes(const StateNode::Ptr& curr_node_ptr,
                          std::vector<StateNode::Ptr>& neighbor_nodes);

    /** @brief Vehicle motion model for state propagation. */
    inline void DynamicModel(const double& step_size, const double& phi, double& x, double& y,
                             double& theta) const;

    /** @brief Normalize angle to [0, 2*pi]. */
    static inline double Mod2Pi(const double& x);

    /** @brief Check if a point is outside map boundaries. */
    bool BeyondBoundary(const Vec2d& pt) const;

    /** @brief Release dynamically allocated memory. */
    void ReleaseMemory();

    /** @brief Pointer to occupancy grid map data. */
    uint8_t* map_data_ = nullptr;

    double STATE_GRID_RESOLUTION_{}, MAP_GRID_RESOLUTION_{};
    double ANGULAR_RESOLUTION_{};
    int STATE_GRID_SIZE_X_{}, STATE_GRID_SIZE_Y_{}, STATE_GRID_SIZE_PHI_{};
    int MAP_GRID_SIZE_X_{}, MAP_GRID_SIZE_Y_{};

    double map_x_lower_{}, map_x_upper_{}, map_y_lower_{}, map_y_upper_{};

    StateNode::Ptr terminal_node_ptr_ = nullptr;
    std::vector<std::vector<std::vector<StateNode::Ptr>>> state_node_map_;
    std::multimap<double, StateNode::Ptr> openset_;

    double wheel_base_;
    double segment_length_;
    double move_step_size_;
    double steering_radian_step_size_;
    double steering_radian_{32.0 * M_PI / 180.0};
    double tie_breaker_;

    double shot_distance_;
    int segment_length_discrete_num_;
    int steering_discrete_num_{4};
    double steering_penalty_;
    double reversing_penalty_;
    double steering_change_penalty_;

    double path_length_ = 0.0;

    std::shared_ptr<RSPath> rs_path_ptr_;
    std::shared_ptr<DubinsPath> dc_path_ptr_;

    VecXd vehicle_shape_;
    MatXd vehicle_shape_discrete_;

    double check_collision_use_time = 0.0;
    int num_check_collision = 0;
    int visited_node_number_ = 0;
};

}  // namespace ogm_planners
}  // namespace navigation
