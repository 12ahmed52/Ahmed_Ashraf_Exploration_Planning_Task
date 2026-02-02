#pragma once

#include "navigation_ogm_planners/types.hpp"

/**
 * @brief Error codes returned by Dubins path calculations.
 */
enum class ErrorCode
{
    EDUBOK = 0,         ///< No error, successful computation
    EDUBCOCONFIGS = 1,  ///< Configuration error
    EDUBPARAM = 2,      ///< Invalid parameters
    EDUBBADRHO = 3,     ///< Invalid turning radius
    EDUBNOPATH = 4      ///< No feasible path found
};

/**
 * @brief Types of Dubins paths.
 */
enum class DubinsPathType
{
    LSL = 0,  ///< Left-Straight-Left
    LSR = 1,  ///< Left-Straight-Right
    RSL = 2,  ///< Right-Straight-Left
    RSR = 3,  ///< Right-Straight-Right
    RLR = 4,  ///< Right-Left-Right
    LRL = 5   ///< Left-Right-Left
};

/**
 * @brief Representation of a Dubins path.
 *
 * Stores initial state, parameters, path type, and turning radius.
 */
class Dubins
{
   public:
    double qi[3];         ///< Initial configuration [x, y, theta]
    double param[3];      ///< Segment lengths for the path
    double rho{};         ///< Minimum turning radius
    DubinsPathType type;  ///< Type of path (LSL, RSR, etc.)
};

/**
 * @brief Stores intermediate calculations for Dubins path.
 *
 * Used internally for computing segment lengths and angles.
 */
class DubinsIntermediateResults
{
   public:
    double alpha{};  ///< Start angle
    double beta{};   ///< End angle
    double d{};      ///< Distance between centers
    double sa{};     ///< Sine of alpha
    double sb{};     ///< Sine of beta
    double ca{};     ///< Cosine of alpha
    double cb{};     ///< Cosine of beta
    double c_ab{};   ///< Cosine of alpha minus beta
    double d_sq{};   ///< Squared distance between centers
};

/**
 * @brief Types of path segments.
 */
enum class SegmentType
{
    L_SEG = 0,  ///< Left turn segment
    S_SEG = 1,  ///< Straight segment
    R_SEG = 2   ///< Right turn segment
};

/**
 * @brief Segment type lookup for each Dubins path type.
 */
constexpr std::array<std::array<SegmentType, 3>, 6> DIRDATA{{
    {{SegmentType::L_SEG, SegmentType::S_SEG, SegmentType::L_SEG}},  // LSL
    {{SegmentType::L_SEG, SegmentType::S_SEG, SegmentType::R_SEG}},  // LSR
    {{SegmentType::R_SEG, SegmentType::S_SEG, SegmentType::L_SEG}},  // RSL
    {{SegmentType::R_SEG, SegmentType::S_SEG, SegmentType::R_SEG}},  // RSR
    {{SegmentType::R_SEG, SegmentType::L_SEG, SegmentType::R_SEG}},  // RLR
    {{SegmentType::L_SEG, SegmentType::R_SEG, SegmentType::L_SEG}}   // LRL
}};

/**
 * @brief Dubins path planner.
 *
 * Computes shortest path between two configurations for a vehicle with
 * a minimum turning radius. Provides path sampling and distance calculation.
 */
class DubinsPath
{
   public:
    /**
     * @brief Construct a new DubinsPath object.
     * @param turning_radius Minimum turning radius of the vehicle.
     */
    DubinsPath(double turning_radius);

    /**
     * @brief Compute the shortest Dubins path distance between two states.
     *
     * @param x1 Start x
     * @param y1 Start y
     * @param theta1 Start orientation
     * @param x2 Goal x
     * @param y2 Goal y
     * @param theta2 Goal orientation
     * @return double Path length
     */
    double Distance(double x1, double y1, double theta1, double x2, double y2, double theta2);

    /**
     * @brief Generate the Dubins path points between start and goal.
     *
     * @param start_state Start configuration [x, y, theta]
     * @param goal_state Goal configuration [x, y, theta]
     * @param step_size Sampling resolution along the path
     * @param length Total path length (output)
     * @return VectorVec3d Sampled path points
     */
    VectorVec3d GetDCPath(const Vec3d& start_state, const Vec3d& goal_state, const double step_size,
                          double& length);

   private:
    /**
     * @brief Compute the shortest path type and segment lengths.
     * @return 0 on success
     */
    int dubins_shortest_path(Dubins& path, double q0[3], double q1[3], double rho);

    double dubins_path_length(Dubins& path);  ///< Compute total path length
    int dubins_word(DubinsIntermediateResults& in, DubinsPathType pathType, double out[3]);
    int dubins_intermediate_results(DubinsIntermediateResults& in, double q0[3], double q1[3],
                                    double rho);

    // Path type specific calculations
    int dubins_LSL(DubinsIntermediateResults& in, double out[3]);
    int dubins_RSL(DubinsIntermediateResults& in, double out[3]);
    int dubins_LSR(DubinsIntermediateResults& in, double out[3]);
    int dubins_RSR(DubinsIntermediateResults& in, double out[3]);
    int dubins_LRL(DubinsIntermediateResults& in, double out[3]);
    int dubins_RLR(DubinsIntermediateResults& in, double out[3]);

    int dubins_path_sample_many(Dubins& path, double stepSize, double length,
                                VectorVec3d& sampled_path);  ///< Sample path at multiple points
    int dubins_path_sample(Dubins& path, double t, double q[3],
                           double length);  ///< Sample single point
    void dubins_segment(double t, double qi[3], double qt[3],
                        SegmentType type);  ///< Compute segment point

    double fmodr(double x, double y);  ///< Modulo for floating point
    double mod2pi(double theta);       ///< Normalize angle to [0, 2pi]

    double m_minimum_turning_radius{1.0};  ///< Minimum turning radius
};
