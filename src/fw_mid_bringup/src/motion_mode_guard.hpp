#pragma once
#include <cmath>

// A change in wheel kinematics must not replay the previous motion while waiting.
// The caller sends zero whenever allow() is false. Time is steady/monotonic.
class MotionModeGuard {
public:
  MotionModeGuard(double stable_s, double stop_s)
  : stable_s_(stable_s), stop_s_(stop_s) {}

  bool allow(int mode, double now, bool fresh_command, bool stopped) {
    if (mode == 0) { cancel(); return true; } // explicit stop always passes
    if (!waiting_ && mode == active_) { return true; }
    if (!waiting_) {
      waiting_ = true; zero_since_ = now; candidate_ = mode; stable_since_ = now;
    }
    if (candidate_ != mode || !fresh_command) {
      candidate_ = mode; stable_since_ = now;
    }
    if (!fresh_command || !stopped || now - zero_since_ < stop_s_ ||
        now - stable_since_ < stable_s_) { return false; }
    active_ = mode; waiting_ = false; return true;
  }
  void cancel() { waiting_ = false; candidate_ = 0; }
  // Dedicated station motion is not filtered; confirm the next navigation mode.
  void station() { cancel(); active_ = 99; }
private:
  int active_{99}, candidate_{0};
  bool waiting_{false};
  double zero_since_{0.}, stable_since_{0.}, stable_s_, stop_s_;
};
