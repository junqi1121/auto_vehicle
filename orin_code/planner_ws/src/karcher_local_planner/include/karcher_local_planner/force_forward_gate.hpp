#pragma once
#include <cmath>

namespace control {
struct DrivePermission {
  bool command_fresh=false,command_valid=false,healthy=false,interaction_ok=false;
  bool obstacle_stop=true,force_requested=false,force_authorized=false;
};
inline bool mustBrake(const DrivePermission& permission) {
  return !permission.command_fresh || !permission.command_valid || !permission.healthy ||
      !permission.interaction_ok || (permission.force_requested && !permission.force_authorized) ||
      (!permission.force_authorized && permission.obstacle_stop);
}
// One release must be seen AFTER entering auto (or losing joystick freshness).
// A held while engaging auto cannot accidentally request an obstacle override.
class ForceForwardGate {
  bool released_=false, held_=false, auto_=false;
  double received_=-1;
public:
  void cancel() { released_=false; held_=false; }
  void mode(bool automatic) {
    if (automatic!=auto_) { released_=false; held_=false; received_=-1; }
    auto_=automatic;
  }
  void joy(bool pressed,bool brake,double now,double timeout) {
    if (received_<0 || now-received_>timeout) released_=false;
    received_=now;
    if (!auto_ || brake) { released_=false; held_=false; return; }
    if (!pressed) released_=true;
    held_=pressed && released_;
  }
  bool requested(double now,double timeout) const {
    return auto_ && held_ && received_>=0 && std::isfinite(now) &&
           now>=received_ && now-received_<=timeout;
  }
};
} // namespace control
