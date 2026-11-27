/** pid.hpp
 * Copyright (C) 2024 Shuo SUN & Advanced Robotics Center, National University of Singapore
 * MIT License
 */
#pragma once

#include <algorithm>
#include <cmath>

namespace control
{
struct PIDDebug
{
  double error{0.0};
  double p{0.0};
  double i{0.0};
  double d{0.0};
  double dt{0.0};
  double unclamped_output{0.0};
  double output{0.0};
  bool saturated{false};
  bool integral_limited{false};
  bool integration_enabled{false};
  bool integration_blocked{false};
};

class PID
{
 public:
  PID() = default;
  PID(double max, double min, double Kp, double Ki, double Kd,
      double integral_output_limit)
  {
    updateSettings(Kp, Ki, Kd, max, min, integral_output_limit);
  }

  void updateSettings(double Kp, double Ki, double Kd, double max,
                      double min, double integral_output_limit)
  {
    // Store the I contribution itself: positive-to-positive Ki changes then
    // preserve its current output instead of multiplying old error history.
    if (Ki <= 0.0 || Ki_ <= 0.0)
      integral_output_ = 0.0;
    Kp_ = Kp;
    Ki_ = Ki;
    Kd_ = Kd;
    max_ = max;
    min_ = min;
    integral_output_limit_ = std::max(0.0, integral_output_limit);
    integral_output_ = clampIntegral(integral_output_);
  }

  void reset()
  {
    integral_output_ = 0.0;
    pre_error_ = 0.0;
    have_previous_error_ = false;
    debug_ = PIDDebug{};
  }

  void clearPositiveIntegral()
  {
    integral_output_ = std::min(integral_output_, 0.0);
  }

  double calculate(double setpoint, double pv, double dt,
                   bool allow_integration, double output_ceiling)
  {
    debug_ = PIDDebug{};
    const double error = setpoint - pv;
    const bool valid_dt = std::isfinite(dt) && dt > 0.0;
    const double upper = std::max(min_, std::min(max_, output_ceiling));
    debug_.error = error;
    debug_.dt = valid_dt ? dt : 0.0;
    debug_.p = Kp_ * error;
    if (valid_dt && have_previous_error_)
      debug_.d = Kd_ * (error - pre_error_) / dt;

    debug_.integration_enabled = allow_integration && valid_dt && Ki_ > 0.0;
    if (Ki_ <= 0.0)
      integral_output_ = 0.0;
    if (debug_.integration_enabled)
    {
      const double increment = Ki_ * error * dt;
      const double candidate = clampIntegral(integral_output_ + increment);
      debug_.integral_limited = candidate != integral_output_ + increment;
      const double candidate_output = debug_.p + candidate + debug_.d;
      // Do not charge the integrator further into saturation; always permit
      // an update that unwinds it. Limits include stop/overspeed overrides.
      debug_.integration_blocked =
          (candidate_output > upper && increment > 0.0) ||
          (candidate_output < min_ && increment < 0.0);
      if (!debug_.integration_blocked)
        integral_output_ = candidate;
    }
    debug_.i = integral_output_;
    debug_.unclamped_output = debug_.p + debug_.i + debug_.d;
    debug_.output = std::max(min_, std::min(upper, debug_.unclamped_output));
    debug_.saturated = debug_.output != debug_.unclamped_output;
    pre_error_ = error;
    have_previous_error_ = true;
    return debug_.output;
  }

  const PIDDebug& debug() const { return debug_; }

 private:
  double clampIntegral(double value) const
  {
    return std::max(-integral_output_limit_, std::min(integral_output_limit_, value));
  }

  double max_{0.0};
  double min_{0.0};
  double Kp_{0.0};
  double Ki_{0.0};
  double Kd_{0.0};
  double integral_output_limit_{0.0};
  double integral_output_{0.0};
  double pre_error_{0.0};
  bool have_previous_error_{false};
  PIDDebug debug_;
};
} // namespace control
