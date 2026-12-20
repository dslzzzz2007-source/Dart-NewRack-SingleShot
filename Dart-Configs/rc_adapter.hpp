#ifndef DART_CONFIGS_RC_ADAPTER_HPP_
#define DART_CONFIGS_RC_ADAPTER_HPP_

#include <cmath>

#include "ET08A.hpp"

namespace hw_rc = hello_world::remote_control;

/**
 * @brief ET08A to legacy DT7 interface adapter.
 *
 * J4/J3/J1/J2 map to left-horizontal, left-vertical, right-horizontal and
 * right-vertical. SB/SC are the two three-position mode switches. SA emulates
 * the DT7 wheel so the existing momentary toggle logic remains available.
 */
class RcAdapter : public hw_rc::ET08A
{
 public:
  RcAdapter() : hw_rc::ET08A(DefaultConfig()) {}

  float rc_lh(void) const { return ApplyAxisDeadband(J4()); }
  float rc_lv(void) const { return ApplyAxisDeadband(J3()); }
  float rc_rh(void) const { return ApplyAxisDeadband(J1()); }
  float rc_rv(void) const { return ApplyAxisDeadband(J2()); }

  float rc_wheel(void) const
  {
    switch (SA()) {
      case hw_rc::SwitchState::kDown:
        return 1.0f;
      case hw_rc::SwitchState::kUp:
        return -1.0f;
      default:
        return 0.0f;
    }
  }

  hw_rc::SwitchState rc_l_switch(void) const { return SB(); }
  hw_rc::SwitchState rc_r_switch(void) const { return SC(); }

 private:
  static float ApplyAxisDeadband(float value)
  {
    constexpr float kAxisDeadband = 0.08f;
    return (std::fabs(value) < kAxisDeadband) ? 0.0f : value;
  }

  static hw_rc::ET08AConfig DefaultConfig()
  {
    hw_rc::ET08AConfig config;
    config.offline_tick_thres = 100u;
    return config;
  }
};

#endif  // DART_CONFIGS_RC_ADAPTER_HPP_
