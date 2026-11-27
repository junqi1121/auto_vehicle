#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>
#include "path_tracker/pid.hpp"

namespace control
{
struct SpeedSettings
{
  double kp{4.0}, ki{0.0}, kd{0.0};
  double integral_limit{5.0}, correction_limit{10.0};
  double reference_accel{0.20}, reference_decel{1.50};
  double throttle_rise{20.0}, throttle_fall{100.0};
  double overspeed_enter{0.20}, overspeed_exit{0.05}, max_dt{0.25};
  double turn_brake_limit{50.0}, turn_brake_kp{40.0};
  double turn_brake_enter{0.30}, turn_brake_exit{0.10};
  double brake_kp{0.5}, brake_ki{0.01}, brake_kd{0.0};
  double brake_integral_limit{0.1}, brake_output_limit{1.0}, brake_tanh_gain{2.5};
};

struct SpeedDebug
{
  PIDDebug pid, brake_pid;
  double requested{0.0}, effective_target{0.0}, reference{0.0}, base{0.0};
  double correction{0.0}, raw_command{0.0}, command{0.0};
  bool active{false}, stop{false}, overspeed{false}, braking{false};
  bool turn_braking{false};
  double turn_brake_final_percent{0.0};
  bool slew_limited{false}, map_capped{false}, startup_fade{false};
  std::string reason{"Inactive"};
};

// Positive outputs are FINAL throttle percentage points; negative outputs retain
// the legacy tracker brake mapping and are shaped again by the existing mux.
class SpeedController
{
 public:
  bool setTable(const std::vector<std::pair<double, double>>& points)
  {
    table_.clear();
    reset();
    for (const auto& point : points)
    {
      if (!std::isfinite(point.first) || !std::isfinite(point.second) ||
          point.first <= 0.0 || point.second <= 0.0 || point.second > 100.0 ||
          (!table_.empty() && (point.first <= table_.back().first ||
                              point.second < table_.back().second)))
      {
        table_.clear();
        return false;
      }
      table_.push_back(point);
    }
    return table_.size() >= 2;
  }

  bool tableValid() const { return table_.size() >= 2; }
  double maximumSpeed() const { return tableValid() ? table_.back().first : 0.0; }
  const SpeedDebug& debug() const { return debug_; }

  void configure(const SpeedSettings& settings)
  {
    if (settings.ki <= 0.0 || settings_.ki <= 0.0)
      integral_ = 0.0;
    if (settings.kd != settings_.kd)
      derivative_ = 0.0;
    settings_ = settings;
    integral_ = clamp(integral_, -settings_.integral_limit, settings_.integral_limit);
    brake_pid_.updateSettings(settings_.brake_kp, settings_.brake_ki, settings_.brake_kd,
        settings_.brake_output_limit, -settings_.brake_output_limit,
        settings_.brake_integral_limit);
  }

  void reset()
  {
    integral_ = reference_ = last_command_ = derivative_ = 0.0;
    initialized_ = have_measurement_ = overspeed_ = turn_braking_ = false;
    have_limit_ = false;
    brake_pid_.reset();
    debug_ = SpeedDebug{};
  }

  double update(double requested, double measured, double hard_limit, double dt,
                double measurement_stamp, bool autonomous, bool feedback_valid,
                bool curve_speed_reduced=false)
  {
    debug_ = SpeedDebug{};
    debug_.requested = requested;
    debug_.active = autonomous && feedback_valid && tableValid();
    if (!autonomous)
    {
      reset();
      debug_.requested = requested;
      return 0.0;
    }
    if (!std::isfinite(requested) || !std::isfinite(hard_limit) ||
        !std::isfinite(measured) || !feedback_valid || !tableValid())
    {
      clearTraction();
      debug_.stop = true;
      debug_.reason = !tableValid() ? "Invalid throttle table: stopping" : "Invalid or stale reference/feedback: stopping";
      return brake(-1.0, std::isfinite(measured) ? std::max(0.0, measured) : 0.0, dt);
    }
    if (requested <= 0.0 || hard_limit <= 0.0)
    {
      clearTraction();
      debug_.stop = true;
      debug_.reason = requested < 0.0 ? "Endpoint stop" : "Speed-limit stop";
      return brake(std::min(requested, 0.0), measured, dt);
    }
    if (!std::isfinite(dt) || dt <= 0.0 || dt > settings_.max_dt)
    {
      clearTraction();
      debug_.reason = "Control timing reset";
      return 0.0;
    }
    brake_pid_.reset();
    const double target = std::min(std::min(requested, hard_limit), maximumSpeed());
    debug_.effective_target = target;
    debug_.map_capped = target < std::min(requested, hard_limit);
    if (!initialized_)
    {
      reference_ = clamp(measured, 0.0, target);
      initialized_ = true;
    }
    const double change = target-reference_;
    reference_ += clamp(change, -settings_.reference_decel*dt, settings_.reference_accel*dt);
    // Comfort shaping never leaves the reference above a new hard speed limit.
    reference_ = clamp(reference_, 0.0, std::min(hard_limit, maximumSpeed()));
    debug_.reference = reference_;
    debug_.base = lookup(reference_);
    debug_.startup_fade = reference_ < table_.front().first;

    // Ordinary errors use the PI trim. Hard-limit overspeed additionally coasts,
    // with hysteresis, without deleting the learned cruise correction.
    const bool reduced = have_limit_ && hard_limit < last_limit_-1e-6;
    last_limit_ = hard_limit;
    have_limit_ = true;
    const double excess = measured-hard_limit;
    if (!overspeed_ && (excess >= settings_.overspeed_enter ||
                       (reduced && excess > settings_.overspeed_exit)))
      overspeed_ = true;
    else if (overspeed_ && excess <= settings_.overspeed_exit)
      overspeed_ = false;
    debug_.overspeed = overspeed_;

    PIDDebug& pid = debug_.pid;
    pid.error = reference_-measured;
    pid.dt = dt;
    pid.p = settings_.kp*pid.error;
    // Differentiate the measurement at its own sample interval. Holding the last
    // derivative between 10 Hz odometry updates avoids 20 Hz step/zero spikes.
    if (std::isfinite(measurement_stamp) &&
        (!have_measurement_ || measurement_stamp != last_measurement_stamp_))
    {
      const double measurement_dt = measurement_stamp-last_measurement_stamp_;
      derivative_ = have_measurement_ && measurement_dt > 0.0 && measurement_dt <= settings_.max_dt ?
          -settings_.kd*(measured-last_measurement_)/measurement_dt : 0.0;
      last_measurement_ = measured;
      last_measurement_stamp_ = measurement_stamp;
      have_measurement_ = true;
    }
    pid.d = derivative_;
    if (settings_.ki <= 0.0)
      integral_ = 0.0;
    const double turn_excess=measured-target;
    if (!curve_speed_reduced || settings_.turn_brake_limit<=0.0 || settings_.turn_brake_kp<=0.0)
      turn_braking_=false;
    else if (turn_braking_ && turn_excess<=settings_.turn_brake_exit)
      turn_braking_=false;
    else if (!turn_braking_ && turn_excess>=settings_.turn_brake_enter)
      turn_braking_=true;
    debug_.turn_braking=turn_braking_;
    if (turn_braking_)
    {
      // Use measured overspeed against the curve target, not the slower shaped
      // reference. Freeze traction I and resume through the existing rise ramp.
      pid.i=integral_;
      const double final_percent=clamp(settings_.turn_brake_kp*
          std::max(0.0,turn_excess-settings_.turn_brake_exit),0.0,settings_.turn_brake_limit);
      debug_.turn_brake_final_percent=final_percent;
      debug_.braking=true;
      debug_.reason="Curve target exceeded: proportional turn braking";
      // The normal negative-command HL-mux branch has a fixed gain of 2.5.
      // Invert that mapping so final_percent is the demand AFTER mux shaping.
      constexpr double mux_gain=2.5;
      const double normalized=clamp(final_percent,0.0,100.0)/100.0;
      debug_.command=-100.0*std::atanh(normalized*std::tanh(mux_gain))/mux_gain;
      debug_.raw_command=debug_.command;
      last_command_=0.0;
      return debug_.command;
    }
    if (overspeed_)
    {
      pid.i = integral_;
      pid.unclamped_output = pid.p+pid.i+pid.d;
      pid.output = clamp(pid.unclamped_output, -settings_.correction_limit, settings_.correction_limit);
      debug_.correction = pid.output;
      debug_.raw_command = debug_.base+pid.output;
      debug_.reason = "Hard speed limit exceeded: coasting";
      last_command_ = debug_.command = 0.0;
      return 0.0;
    }

    pid.integration_enabled = settings_.ki > 0.0;
    const double increment = pid.integration_enabled ? settings_.ki*pid.error*dt : 0.0;
    const double candidate = clamp(integral_+increment, -settings_.integral_limit, settings_.integral_limit);
    pid.integral_limited = candidate != integral_+increment;
    const double candidate_raw = debug_.base+pid.p+candidate+pid.d;
    const double candidate_applied = applyLimits(pid.p+candidate+pid.d, dt);
    // Include the lookup bias, correction cap, actuator bounds and slew limits
    // in anti-windup. Permit integration that unwinds an active limit.
    pid.integration_blocked = (candidate_raw > candidate_applied+1e-9 && increment > 0.0) ||
                              (candidate_raw < candidate_applied-1e-9 && increment < 0.0);
    if (!pid.integration_blocked)
      integral_ = candidate;
    pid.i = integral_;
    pid.unclamped_output = pid.p+pid.i+pid.d;
    pid.output = clamp(pid.unclamped_output, -settings_.correction_limit, settings_.correction_limit);
    debug_.correction = pid.output;
    debug_.raw_command = debug_.base+pid.output;
    debug_.command = applyLimits(pid.unclamped_output, dt);
    const double bounded = clamp(debug_.raw_command, 0.0, 100.0);
    debug_.slew_limited = std::fabs(debug_.command-bounded) > 1e-9;
    pid.saturated = std::fabs(debug_.base+pid.unclamped_output-debug_.command) > 1e-9;
    debug_.reason = debug_.map_capped ? "Target capped to calibrated coverage" : "Lookup + PID traction";
    last_command_ = debug_.command;
    return debug_.command;
  }

 private:
  static double clamp(double value, double low, double high)
  { return std::max(low, std::min(high, value)); }

  void clearTraction()
  {
    integral_ = reference_ = last_command_ = derivative_ = 0.0;
    initialized_ = have_measurement_ = overspeed_ = have_limit_ = turn_braking_ = false;
  }

  double lookup(double speed) const
  {
    // Fade in the FIRST MEASURED command only during low-speed startup. This is
    // a transient shaping rule, not an invented steady-state calibration point.
    if (speed <= table_.front().first)
      return table_.front().second*std::max(0.0, speed)/table_.front().first;
    for (std::size_t i=1; i<table_.size(); ++i)
      if (speed <= table_[i].first)
      {
        const auto& a=table_[i-1];
        const auto& b=table_[i];
        return a.second+(b.second-a.second)*(speed-a.first)/(b.first-a.first);
      }
    return table_.back().second;
  }

  double applyLimits(double correction, double dt) const
  {
    const double bounded = clamp(debug_.base+clamp(correction, -settings_.correction_limit,
                                                   settings_.correction_limit), 0.0, 100.0);
    return clamp(bounded, std::max(0.0, last_command_-settings_.throttle_fall*dt),
                          std::min(100.0, last_command_+settings_.throttle_rise*dt));
  }

  double brake(double target, double speed, double dt)
  {
    const double valid_dt = std::isfinite(dt) && dt > 0.0 && dt <= settings_.max_dt ? dt : 0.0;
    const double output = brake_pid_.calculate(target, speed, valid_dt, false, 0.0);
    const double gain = settings_.brake_tanh_gain;
    debug_.command = 100.0*(gain > 1e-6 ? std::tanh(gain*output)/std::tanh(gain) : output);
    debug_.command = clamp(debug_.command, -100.0, 0.0);
    debug_.brake_pid = brake_pid_.debug();
    debug_.braking = true;
    last_command_ = 0.0;
    return debug_.command;
  }

  SpeedSettings settings_;
  SpeedDebug debug_;
  PID brake_pid_;
  std::vector<std::pair<double,double>> table_;
  double integral_{0.0}, reference_{0.0}, last_command_{0.0}, derivative_{0.0};
  double last_measurement_{0.0}, last_measurement_stamp_{0.0}, last_limit_{0.0};
  bool initialized_{false}, have_measurement_{false}, overspeed_{false}, have_limit_{false};
  bool turn_braking_{false};
};
} // namespace control
