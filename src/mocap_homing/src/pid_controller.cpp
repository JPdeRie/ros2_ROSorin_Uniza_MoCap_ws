/**
 * @file pid_controller.cpp
 * @brief Implementation of the discrete-time PIDController class.
 */

#include "mocap_homing/pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace mocap_homing
{

PIDController::PIDController(
  double kp,
  double ki,
  double kd,
  double max_output,
  double max_integral)
: kp_(kp),
  ki_(ki),
  kd_(kd),
  max_output_(std::abs(max_output)),
  max_integral_(std::abs(max_integral)),
  integral_(0.0),
  prev_error_(0.0),
  has_prev_error_(false)
{
}

void PIDController::setGains(
  double kp,
  double ki,
  double kd,
  double max_output,
  double max_integral)
{
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  max_output_ = std::abs(max_output);
  max_integral_ = std::abs(max_integral);
}

double PIDController::compute(double error, double dt)
{
  if (dt <= 0.0 || !std::isfinite(error) || !std::isfinite(dt)) {
    return 0.0;
  }

  // Proportional term
  const double p_term = kp_ * error;

  // Integral term with symmetric anti-windup clamping
  integral_ += error * dt;
  integral_ = std::clamp(integral_, -max_integral_, max_integral_);
  const double i_term = ki_ * integral_;

  // Derivative term (suppressed on first cycle to avoid derivative kick)
  double d_term = 0.0;
  if (has_prev_error_) {
    d_term = kd_ * ((error - prev_error_) / dt);
  }
  prev_error_ = error;
  has_prev_error_ = true;

  const double output = p_term + i_term + d_term;
  return std::clamp(output, -max_output_, max_output_);
}

void PIDController::reset()
{
  integral_ = 0.0;
  prev_error_ = 0.0;
  has_prev_error_ = false;
}

}  // namespace mocap_homing