#include "navigation_longitudinal_controller/pid.hpp"

namespace navigation
{
namespace longitudinal_controller
{

/**
 * @brief Construct a new PID controller with default parameters.
 *
 * Defaults:
 * - Kp = 0.5, Ki = 0.0, Kd = 0.1
 * - Output limits [-100, 100]
 * - Deadband 0.07
 * - Low-pass filter alpha = 0.8
 * - Feedforward gain = 0
 * - Max rate of change = 50.0
 * - Max setpoint rate = 20.0
 */
PID::PID()
    : m_Kp(0.5),
      m_Ki(0.0),
      m_Kd(0.1),
      m_max_output(100.0),
      m_min_output(-100.0),
      m_error(0.0),
      m_previous_error(0.0),
      m_integral(0.0),
      m_derivative(0.0),
      m_current_state(0.0),
      m_filtered_state(0.0),
      m_setpoint(0.0),
      m_target_setpoint(0.0),
      m_output(0.0),
      m_previous_output(0.0),
      m_min_error(0.07),
      m_enabled(true),
      m_alpha_filter(0.8),  // faster response
      m_feedforward_gain(0.0),
      m_max_rate_of_change(50.0),
      m_max_setpoint_rate(20.0)
{
    m_last_time = std::chrono::steady_clock::now();
}

/**
 * @brief Set PID gains and output saturation limits.
 */
void PID::set_pid_parameters(double Kp, double Ki, double Kd, double max_output, double min_output)
{
    m_Kp = Kp;
    m_Ki = Ki;
    m_Kd = Kd;
    m_max_output = max_output;
    m_min_output = min_output;
}

/**
 * @brief Update the measured system state.
 *
 * Applies a low-pass filter to reduce measurement noise.
 */
void PID::update_current_state(double current_state_raw)
{
    m_filtered_state =
        m_alpha_filter * m_filtered_state + (1.0 - m_alpha_filter) * current_state_raw;
}

/**
 * @brief Set the target setpoint for the controller.
 *
 * The setpoint is internally rate-limited.
 */
void PID::update_target_setpoint(double setpoint)
{
    m_target_setpoint = setpoint;
}

/**
 * @brief Reset the integral term of the controller.
 */
void PID::reset_integral(double integral)
{
    m_integral = integral;
}

/**
 * @brief Compute the PID output.
 *
 * Steps:
 * 1. Compute elapsed time since last call
 * 2. Smoothly ramp setpoint to target
 * 3. Compute error (with deadband)
 * 4. Update derivative with low-pass filtering
 * 5. Update integral with clamping (anti-windup)
 * 6. Compute feedforward term
 * 7. Combine P, I, D, feedforward
 * 8. Clamp and rate-limit output
 */
double PID::solve()
{
    m_current_time = std::chrono::steady_clock::now();
    m_dt = std::chrono::duration<double>(m_current_time - m_last_time);
    double dt = std::max(m_dt.count(), 1e-3);

    // --- Setpoint rate limiting ---
    double max_step = m_max_setpoint_rate * dt;
    double delta_setpoint = m_target_setpoint - m_setpoint;
    if (std::abs(delta_setpoint) > max_step)
        m_setpoint += std::copysign(max_step, delta_setpoint);
    else
        m_setpoint = m_target_setpoint;

    // --- Error calculation ---
    m_error = m_setpoint - m_filtered_state;
    if (std::abs(m_error) < m_min_error) m_error = 0.0;

    // --- Derivative (low-pass filtered) ---
    double raw_derivative = (m_error - m_previous_error) / dt;
    double alpha_d = 0.8;  // smoother derivative
    m_derivative = alpha_d * m_derivative + (1.0 - alpha_d) * raw_derivative;

    // --- Integral with clamping (anti-windup) ---
    m_integral += m_error * dt;
    double max_integral = m_max_output / std::max(m_Ki, 1e-6);
    double min_integral = m_min_output / std::max(m_Ki, 1e-6);
    m_integral = std::clamp(m_integral, min_integral, max_integral);

    // --- Feedforward term ---
    double feedforward = m_feedforward_gain * m_setpoint;

    // --- PID output ---
    m_output = feedforward + m_Kp * m_error + m_Ki * m_integral + m_Kd * m_derivative;

    // --- Clamp output ---
    m_output = std::clamp(m_output, m_min_output, m_max_output);

    // --- Rate limiting ---
    double max_delta_output = m_max_rate_of_change * dt;
    double delta_output = m_output - m_previous_output;
    if (std::abs(delta_output) > max_delta_output)
        m_output = m_previous_output + std::copysign(max_delta_output, delta_output);

    // --- Update previous values ---
    m_previous_error = m_error;
    m_previous_output = m_output;
    m_last_time = m_current_time;

    return m_output;
}

}  // namespace longitudinal_controller
}  // namespace navigation
