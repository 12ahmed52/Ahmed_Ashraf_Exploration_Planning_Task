#pragma once

#include <cmath>
#include <limits>

#include "navigation_ogm_planners/types.hpp"

/**
 * @brief Class for computing Reeds-Shepp paths between two poses.
 *
 * This class provides methods to calculate the shortest path
 * for a vehicle with a minimum turning radius, considering
 * forward and backward motions.
 */
class RSPath
{
   public:
    /**
     * @brief Deleted default constructor to enforce specifying a turning radius.
     */
    RSPath() = delete;

    /**
     * @brief Constructor with a minimum turning radius.
     * @param turning_radius Minimum turning radius of the vehicle
     */
    explicit RSPath(double turning_radius = 1.0);

    /**
     * @brief Types of Reeds-Shepp path segments.
     */
    enum RSPathSegmentType
    {
        N = 0, /**< None / empty segment */
        L = 1, /**< Left turn */
        S = 2, /**< Straight */
        R = 3  /**< Right turn */
    };

    /** @brief Lookup table for RS path segment types. */
    static const RSPathSegmentType RS_path_segment_type[18][5];

    /**
     * @brief Container for a computed RS path and its segment lengths.
     */
    struct RSPathData
    {
       public:
        /**
         * @brief Constructor for RSPathData.
         * @param type Array of segment types
         * @param t Length of first segment
         * @param u Length of second segment
         * @param v Length of third segment
         * @param w Length of fourth segment
         * @param x Length of fifth segment
         */
        explicit RSPathData(const RSPathSegmentType* type = RS_path_segment_type[0],
                            double t = std::numeric_limits<double>::max(), double u = 0.0,
                            double v = 0.0, double w = 0.0, double x = 0.0)
            : type_(type)
        {
            length_[0] = t;
            length_[1] = u;
            length_[2] = v;
            length_[3] = w;
            length_[4] = x;
            total_length_ = std::fabs(length_[0]) + std::fabs(length_[1]) + std::fabs(length_[2]) +
                            std::fabs(length_[3]) + std::fabs(length_[4]);
        }

        /**
         * @brief Get total length of the RS path.
         * @return Total length
         */
        double Length() const
        {
            return total_length_;
        }

       public:
        double length_[5]{};            /**< Lengths of individual segments */
        const RSPathSegmentType* type_; /**< Segment types in order */

       private:
        double total_length_; /**< Total length of the path */
    };

    /**
     * @brief Compute the shortest RS path distance between two poses.
     * @param x_0 Start x
     * @param y_0 Start y
     * @param yaw_0 Start orientation
     * @param x_1 Goal x
     * @param y_1 Goal y
     * @param yaw_1 Goal orientation
     * @return Path distance
     */
    double Distance(double x_0, double y_0, double yaw_0, double x_1, double y_1, double yaw_1);

    /**
     * @brief Get the RS path as a vector of sampled points.
     * @param start_state Start pose (x, y, yaw)
     * @param goal_state Goal pose (x, y, yaw)
     * @param step_size Sampling interval
     * @param length Output total path length
     * @return Vector of sampled 3D points (x, y, yaw)
     */
    TypeVectorVecd<3> GetRSPath(const Vec3d& start_state, const Vec3d& goal_state, double step_size,
                                double& length);

    /**
     * @brief Compute RS path from individual coordinates.
     */
    RSPathData GetRSPath(double x_0, double y_0, double yaw_0, double x_1, double y_1,
                         double yaw_1);

    /**
     * @brief Compute RS path from a single pose (for internal use).
     */
    RSPathData GetRSPath(double x, double y, double phi);

   private:
    /** @brief Helper methods to compute RS path segment types. */
    static void CSC(double x, double y, double phi, RSPathData& path);
    void CCC(double x, double y, double phi, RSPathData& path);
    static void CCCC(double x, double y, double phi, RSPathData& path);
    static void CCSC(double x, double y, double phi, RSPathData& path);
    static void CCSCC(double x, double y, double phi, RSPathData& path);

    /** @brief Inline mathematical helpers. */
    static inline double Mod2Pi(double x);
    static inline void Polar(double x, double y, double& r, double& theta);
    static inline void TauOmega(double u, double v, double xi, double eta, double phi, double& tau,
                                double& omega);

    /** @brief RS path segment solvers. */
    static inline bool LpSpLp(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpSpRp(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRmL(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRupLumRm(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRumLumRp(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRmSmLm(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRmSmRm(double x, double y, double phi, double& t, double& u, double& v);
    static inline bool LpRmSLmRp(double x, double y, double phi, double& t, double& u, double& v);

   private:
    /** @brief Minimum turning radius of the vehicle. */
    double turning_radius_ = 1.0;
};
