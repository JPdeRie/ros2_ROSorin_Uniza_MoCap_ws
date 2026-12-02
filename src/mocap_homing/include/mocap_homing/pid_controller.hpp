/**
 * @file pid_controller.hpp
 * @brief Discrete-time PID controller with anti-windup and output clamping.
 */

#ifndef MOCAP_HOMING__PID_CONTROLLER_HPP_
#define MOCAP_HOMING__PID_CONTROLLER_HPP_

namespace mocap_homing
{

/**
 * @class PIDController
 * @brief Standard discrete PID controller with integral clamping and derivative filtering.
 */
class PIDController
{
public:
  /**
   * @brief Construct a new PIDController object.
   * @param kp Proportional gain.
   * @param ki Integral gain.
   * @param kd Derivative gain.
   * @param max_output Symmetric output saturation limit (must be >= 0).
   * @param max_integral Symmetric integral accumulator clamp (anti-windup).
   */
  PIDController(
    double kp = 0.0,
    double ki = 0.0,
    double kd = 0.0,
    double max_output = 1.0,
    double max_integral = 0.5);

  /**
   * @brief Update gains and limits at runtime.
   * @param kp Proportional gain.
   * @param ki Integral gain.
   * @param kd Derivative gain.
   * @param max_output Symmetric output saturation limit.
   * @param max_integral Symmetric integral clamp.
   */
  void setGains(
    double kp,
    double ki,
    double kd,
    double max_output,
    double max_integral);

  /**
   * @brief Compute the next control output.
   * @param error Current error (target - measurement).
   * @param dt Time elapsed since last update in seconds (must be > 0).
   * @return Saturated control effort.
   */
  double compute(double error, double dt);

  /**
   * @brief Reset internal integral and derivative state.
   */
  void reset();

private:
  double kp_;
  double ki_;
  double kd_;
  double max_output_;
  double max_integral_;

  double integral_;
  double prev_error_;
  bool has_prev_error_;
};

}  // namespace mocap_homing

#endif  // MOCAP_HOMING__PID_CONTROLLER_HPP_