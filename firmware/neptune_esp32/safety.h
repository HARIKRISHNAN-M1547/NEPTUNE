// safety.h - arming, watchdog and slew limiting for the 8 thrusters. Plain C++, host-testable.
//
//   - boot: disarmed, all zero
//   - no valid CMD for WATCHDOG_MS  -> all zero immediately, watchdog flag set
//   - arm = 0                       -> all zero immediately
//   - otherwise outputs move toward the demand no faster than SLEW_PER_S (through zero when
//     the direction changes), which protects the drivers, the battery and the props.
#pragma once
#include "protocol.h"

#define NP_WATCHDOG_MS 500
#define NP_SLEW_PER_S 3000      // permille per second: 0 -> 100 % in about 0.33 s
#define NP_DEADBAND 30          // demands below 3 % are treated as zero (pump will not start)

struct NpSafety {
  int16_t target[NP_N_THRUSTERS] = {0};
  int16_t out[NP_N_THRUSTERS] = {0};     // what is really sent to the drivers
  uint8_t servo = 90;
  bool armed = false;
  bool watchdog = false;
  uint16_t seq = 0;
  uint32_t lastCmdMs = 0;
  bool everGotCmd = false;
  uint32_t lastStepMs = 0;

  void onCmd(uint32_t now, const NpCmd &c) {
    lastCmdMs = now; everGotCmd = true; watchdog = false;
    seq = c.seq; armed = c.arm != 0; servo = c.servo;
    for (int i = 0; i < NP_N_THRUSTERS; i++) {
      int v = c.permille[i];
      if (v > -NP_DEADBAND && v < NP_DEADBAND) v = 0;
      target[i] = (int16_t)v;
    }
  }

  // call often (every 10-20 ms). Returns true if the outputs changed.
  bool update(uint32_t now) {
    if (everGotCmd && (uint32_t)(now - lastCmdMs) > NP_WATCHDOG_MS) watchdog = true;
    bool changed = false;
    if (!armed || watchdog) {                       // emergency: no ramp
      for (int i = 0; i < NP_N_THRUSTERS; i++) { target[i] = 0; if (out[i]) { out[i] = 0; changed = true; } }
      lastStepMs = now;
      return changed;
    }
    uint32_t dt = (uint32_t)(now - lastStepMs);
    lastStepMs = now;
    int maxStep = (int)((uint64_t)NP_SLEW_PER_S * dt / 1000);
    if (maxStep < 1) maxStep = 1;
    for (int i = 0; i < NP_N_THRUSTERS; i++) {
      int d = target[i] - out[i];
      if (d > maxStep) d = maxStep;
      if (d < -maxStep) d = -maxStep;
      if (d) { out[i] = (int16_t)(out[i] + d); changed = true; }
    }
    return changed;
  }
};
