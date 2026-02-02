#pragma once

#include <eigen3/Eigen/Dense>

#include "navigation_ogm_planners/types.hpp"

/**
 * @brief Represents a node in the Hybrid A* search space.
 *
 * This structure stores the state, grid indices, cost values,
 * and parent information for path planning.
 */
struct StateNode
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief Status of the node during search.
     */
    enum NODE_STATUS
    {
        NOT_VISITED = 0, /**< Node has not been visited */
        IN_OPENSET = 1,  /**< Node is in the open set (frontier) */
        IN_CLOSESET = 2  /**< Node has been expanded and is in the closed set */
    };

    /**
     * @brief Direction of motion to reach this node.
     */
    enum DIRECTION
    {
        FORWARD = 0,  /**< Node reached with forward motion */
        BACKWARD = 1, /**< Node reached with backward motion */
        NO = 3        /**< Undefined / not moving */
    };

    /**
     * @brief Deleted default constructor to enforce initialization with grid index.
     */
    StateNode() = delete;

    /**
     * @brief Constructor.
     * @param grid_index 3D grid index of the node (x, y, phi)
     */
    explicit StateNode(const Vec3i& grid_index)
    {
        node_status_ = NOT_VISITED;
        grid_index_ = grid_index;
        parent_node_ = nullptr;
    }

    /**
     * @brief Reset node to initial state (unvisited, no parent).
     */
    void Reset()
    {
        node_status_ = NOT_VISITED;
        parent_node_ = nullptr;
    }

    NODE_STATUS node_status_; /**< Current status of the node in the search */
    DIRECTION direction_{};   /**< Direction of motion to reach this node */

    Vec3d state_;      /**< Continuous state of the node (x, y, theta) */
    Vec3i grid_index_; /**< Discretized grid index of the node */

    double g_cost_{};      /**< Cost from start node to this node */
    double f_cost_{};      /**< Total estimated cost (g + heuristic) */
    int steering_grade_{}; /**< Steering index/grade used to reach this node */

    StateNode* parent_node_; /**< Pointer to parent node in path */
    typedef StateNode* Ptr;  /**< Alias for pointer to node */

    VectorVec3d intermediate_states_; /**< Intermediate states along this segment */
};
