#pragma once

#include "navigation_interfaces/navigation_interfaces.hpp"

namespace navigation
{
namespace ogm_planners
{

/**
 * @brief Base class for occupancy grid map (OGM) planners.
 *
 * This abstract base class defines the interface for all OGM-based path planners.
 * It provides methods to set the start and goal states, the occupancy grid map, and
 * a plan execution method that derived planners must implement.
 */
class OGMPlannerBase
{
   public:
    /**
     * @brief Default constructor.
     */
    OGMPlannerBase() = default;

    /**
     * @brief Virtual destructor for safe polymorphic deletion.
     */
    virtual ~OGMPlannerBase() = default;

    /**
     * @brief Set the start pose of the planner.
     * @param start The starting pose of the vehicle
     */
    virtual void set_start_state(const interfaces::Pose& start) = 0;

    /**
     * @brief Set the goal pose of the planner.
     * @param goal The goal pose of the vehicle
     */
    virtual void set_goal_state(const interfaces::Pose& goal) = 0;

    /**
     * @brief Execute the planning algorithm to generate a trajectory.
     * @param local_path Output trajectory from start to goal
     * @return true if a valid path was found, false otherwise
     */
    virtual bool plan(interfaces::Trajectory& local_path) = 0;

    /**
     * @brief Set the occupancy grid map to be used for planning.
     * @param ogm The occupancy grid map
     */
    virtual void set_ogm(const interfaces::OGM& ogm) = 0;

   protected:
    /** @brief Occupancy grid map used for planning. */
    interfaces::OGM m_ogm;

    /** @brief Start pose of the planner. */
    interfaces::Pose m_start_pose;

    /** @brief Goal pose of the planner. */
    interfaces::Pose m_goal_pose;
};

}  // namespace ogm_planners
}  // namespace navigation
