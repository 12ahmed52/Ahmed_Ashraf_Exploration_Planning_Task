#pragma once

#include <navigation_lateral_controller/pure_pursuit.hpp>

namespace navigation
{
namespace lateral_controller
{

/**
 * @brief Adaptive Pure Pursuit lateral controller.
 *
 * Extends the classical Pure Pursuit controller by dynamically adjusting
 * the lookahead distance and longitudinal velocity based on vehicle speed,
 * path curvature, and dynamic constraints.
 */
class AdaptivePurePursuit : public PurePursuit
{
   public:
    /**
     * @brief Default constructor.
     */
    AdaptivePurePursuit() = default;

    /**
     * @brief Default destructor.
     */
    ~AdaptivePurePursuit() override = default;

    /**
     * @brief Compute lateral and longitudinal control commands.
     *
     * Updates steering and velocity commands using an adaptive lookahead
     * distance strategy that accounts for curvature and vehicle dynamics.
     *
     * @param control_commands Output control commands
     */
    void solve(interfaces::ControlCommands& control_commands) override;

   protected:
    /** @name Lookahead distance tuning parameters */
    ///@{
    double m_lookahead_curvature{1.0};     ///< Curvature influence on lookahead
    double m_ld_velocity_ratio{1.5};       ///< Velocity scaling factor for lookahead
    double m_ld_curvature_ratio{300};      ///< Curvature scaling factor for lookahead
    double m_velocity_ratio{10.0};         ///< Velocity-to-lookahead ratio
    double m_max_lookahead_distance{2.0};  ///< Maximum lookahead distance (meters)
    double m_min_lookahead_distance{1.0};  ///< Minimum lookahead distance (meters)
    ///@}

    /** @name Longitudinal velocity constraints */
    ///@{
    double m_longitudinal_velocity{0.0};      ///< Current longitudinal velocity (m/s)
    double m_max_longitudinal_velocity{3.5};  ///< Maximum longitudinal velocity (m/s)
    double m_min_longitudinal_velocity{1.0};  ///< Minimum longitudinal velocity (m/s)
    double m_increase_rate{0.1};              ///< Velocity increase rate (m/s per step)
    double m_decrease_rate{0.5};              ///< Velocity decrease rate (m/s per step)
    ///@}

    /** @name Dynamic constraints */
    ///@{
    double m_ay_max{0.5};     ///< Maximum lateral acceleration (m/s^2)
    double m_a_acc_max{3.0};  ///< Maximum longitudinal acceleration (m/s^2)
    double m_a_dec_max{2.0};  ///< Maximum longitudinal deceleration (m/s^2)
    double m_dt{0.05};        ///< Controller timestep (seconds)
    ///@}

    double m_prev_target_velocity{0.0};  ///< Previous target velocity (m/s)

    /**
     * @brief Compute adaptive lookahead distance.
     *
     * @param curvature Path curvature at target point
     * @param velocity Current vehicle velocity
     * @return Lookahead distance in meters
     */
    double calculate_lookahead_distace(const double curvature, const double velocity);

    /**
     * @brief Find the lookahead point based on curvature-adaptive distance.
     *
     * @param vehicle_x Vehicle x-position
     * @param vehicle_y Vehicle y-position
     * @param theta Vehicle heading (radians)
     * @param lookahead_index Output index of the lookahead waypoint
     * @param look_ahead_distance Lookahead distance (meters)
     * @param start_index Index to start searching from
     * @return True if a valid lookahead point was found
     */
    bool find_lookahead_curvature_point(double vehicle_x, double vehicle_y, double theta,
                                        size_t& lookahead_index, double look_ahead_distance,
                                        size_t& start_index);
};

}  // namespace lateral_controller
}  // namespace navigation
