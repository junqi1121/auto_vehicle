#pragma once

namespace control {
// Any press can assert a stop, but only a valid release clears it. Losing
// joystick updates while stopped must never resume autonomous motion.
class TemporaryStopGate {
  bool held_=false, auto_=false;
public:
  void mode(bool automatic) { auto_=automatic; }
  void joy(bool pressed,bool valid) {
    if (pressed) held_=true;
    else if (valid) held_=false;
  }
  bool requested() const { return auto_ && held_; }
};
} // namespace control
