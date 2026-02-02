#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

namespace navigation
{
namespace longitudinal_controller
{

/**
 * @brief PID controller for longitudinal control.
 *
 * Implements a discrete-time PID controller with optional:
 * - Output saturation
 * - Rate limiting
 * - Low-pass filtering of the measured state
 * - Feedforward support
 *
 * Intended for longitudinal vehicle control (speed / acceleration / throttle).
 */
class PID
{
   public:
    /**
     * @brief Construct a PID controller with default parameters.
     */
    PID();

    /**
     * @brief Set PID gains and output limits.
     *
     * @param Kp Proportional gain
     * @param Ki Integral gain
     * @param Kd Derivative gain
     * @param max_output Maximum controller output
     * @param min_output Minimum controller output
     */
    void set_pid_parameters(double Kp, double Ki, double Kd, double max_output, double min_output);

    /**
     * @brief Update the current measured state.
     *
     * The raw state may be internally filtered before use.
     *
     * @param current_state_raw Measured system state
     */
    void update_current_state(double current_state_raw);

    /**
     * @brief Update the target setpoint.
     *
     * The setpoint may be rate-limited to avoid aggressive commands.
     *
     * @param setpoint Desired target value
     */
    void update_target_setpoint(double setpoint);

    /**
     * @brief Reset the integral term.
     *
     * Useful for anti-windup or controller reinitialization.
     *
     * @param integral Initial integral value (default = 0.0)
     */
    void reset_integral(double integral = 0.0);

    /**
     * @brief Compute the PID controller output.
     *
     * Uses the elapsed time since the last call to compute
     * integral and derivative terms.
     *
     * @return Controller output after saturation and rate limiting
     */
    double solve();

   private:
    /** @name PID Gains and Limits */
    ///@{
    double m_Kp;          ///< Proportional gain
    double m_Ki;          ///< Integral gain
    double m_Kd;          ///< Derivative gain
    double m_max_output;  ///< Upper output saturation
    double m_min_output;  ///< Lower output saturation
    ///@}

    /** @name Error Terms */
    ///@{
    double m_error;           ///< Current control error
    double m_previous_error;  ///< Previous error
    double m_integral;        ///< Integrated error
    double m_derivative;      ///< Error derivative
    ///@}

    /** @name State Variables */
    ///@{
    double m_current_state;    ///< Raw measured state
    double m_filtered_state;   ///< Filtered state
    double m_setpoint;         ///< Current setpoint
    double m_target_setpoint;  ///< Requested setpoint
    double m_output;           ///< Current output
    double m_previous_output;  ///< Previous output
    ///@}

    /** @name Timing */
    ///@{
    std::chrono::steady_clock::time_point m_last_time;     ///< Previous timestamp
    std::chrono::steady_clock::time_point m_current_time;  ///< Current timestamp
    std::chrono::duration<double> m_dt;                    ///< Time step
    ///@}

    /** @name Controller Options */
    ///@{
    double m_min_error;  ///< Deadband threshold
    bool m_enabled;      ///< Enable / disable controller
    ///@}

    /** @name Configuration Parameters */
    ///@{
    double m_alpha_filter;        ///< Low-pass filter coefficient
    double m_feedforward_gain;    ///< Feedforward gain
    double m_max_rate_of_change;  ///< Output slew-rate limit
    double m_max_setpoint_rate;   ///< Setpoint rate limit
    ///@}
};

}  // namespace longitudinal_controller
}  // namespace navigation
