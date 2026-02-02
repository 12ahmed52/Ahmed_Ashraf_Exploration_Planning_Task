#pragma once

#include "navigation_interfaces/navigation_interfaces.hpp"

namespace navigation
{
namespace lateral_controller
{

/**
 * @brief Abstract base class for lateral vehicle controllers.
 *
 * This interface defines the required methods for any lateral controller
 * (e.g., Pure Pursuit, Stanley, MPC) that computes steering-related commands
 * based on vehicle state, vehicle parameters, and a reference trajectory.
 *
 * Implementations are expected to be stateless with respect to ownership
 * of inputs; all required data is provided via setter methods.
 */
class LateralControllerBase
{
   public:
    /**
     * @brief Virtual destructor.
     */
    virtual ~LateralControllerBase() = default;

    /**
     * @brief Set the current vehicle state.
     *
     * @param vehicle_state Current pose, orientation, and motion state of the vehicle
     */
    virtual void set_vehicle_state(const interfaces::VehicleState& vehicle_state) = 0;

    /**
     * @brief Set vehicle physical and steering parameters.
     *
     * @param vehicle_info Vehicle geometry and steering constraints
     */
    virtual void set_vehicle_info(const interfaces::VehicleInfo& vehicle_info) = 0;

    /**
     * @brief Set the reference trajectory to be followed.
     *
     * Calling this method typically resets internal controller state.
     *
     * @param trajectory Planned reference trajectory
     */
    virtual void set_trajectory(const interfaces::Trajectory& trajectory) = 0;

    /**
     * @brief Compute lateral control commands.
     *
     * Implementations should populate the lateral portion of
     * the control command structure (steering angle and rate).
     *
     * @param control_commands Output control commands
     */
    virtual void solve(interfaces::ControlCommands& control_commands) = 0;
};

}  // namespace lateral_controller
}  // namespace navigation
