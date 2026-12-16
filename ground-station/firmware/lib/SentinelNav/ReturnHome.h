// =============================================================================
//  Return-home state machine  --  UNTESTED ON HARDWARE
// =============================================================================
//  C++ copy of sentinel_command/sim/return_home.py: same states, same RTH_*
//  parameters (nav_config.h == settings.py), same order of checks.
//
//  idle -> align -> drive -> arrived, plus abort:<reason> (stop and hold).
//  Outputs left/right commands only (-1000..1000); the main firmware's safety
//  layer (failsafe, sonar/lidar stops, battery) still has the last word.
//  Starts only on command (mode 2). Mode 0/1 or a lost link -> cancel().
// =============================================================================
#pragma once
#include <Arduino.h>

#include "nav_config.h"

struct RthInput {
  uint32_t nowMs;
  bool hasFixTime;       // a GPS epoch has been seen
  uint32_t fixMs;        // time of the newest GPS epoch (valid or not)
  bool fixValid;
  double lat, lon;       // newest fix
  uint8_t sats;
  float hdop;            // < 0 = unknown
  bool headingValid;
  float headingDeg;      // true heading
  bool compassOk;        // present and calibrated
  bool obstacle;         // sonar / lidar obstacle stop active
  bool navSimulated;
  bool homeSet;
  double homeLat, homeLon;
};

class ReturnHome {
 public:
  // ICD rth_state codes
  enum State : uint8_t {
    IDLE = 0, ALIGN = 1, DRIVE = 2, ARRIVED = 3,
    ABORT_NO_FIX = 10, ABORT_WEAK_FIX = 11, ABORT_NO_COMPASS = 12,
    ABORT_OBSTACLE = 13, ABORT_SIMULATED = 14
  };

  void start(uint32_t nowMs);
  void cancel() { state_ = IDLE; }
  bool active() const { return state_ == ALIGN || state_ == DRIVE; }
  State state() const { return state_; }
  uint8_t code() const { return static_cast<uint8_t>(state_); }

  // Call at RTH_UPDATE_HZ. Writes the motor commands.
  void update(const RthInput& in, int16_t& left, int16_t& right);

  float distanceM() const { return distance_; }
  float errorDeg() const { return error_; }

  // geodesy helpers (same formulas as sentinel_command/core/geo.py)
  static double haversineM(double lat1, double lon1, double lat2, double lon2);
  static double bearingDeg(double lat1, double lon1, double lat2, double lon2);
  static float wrap180(float deg);

 private:
  void abort(State s, int16_t& l, int16_t& r) { state_ = s; l = r = 0; }

  State state_ = IDLE;
  double fixLat_[RTH_AVG_FIXES] = {0};
  double fixLon_[RTH_AVG_FIXES] = {0};
  uint8_t nFixes_ = 0, nextFix_ = 0;
  uint8_t inside_ = 0;
  bool haveLastFixMs_ = false;
  uint32_t lastFixMs_ = 0;
  uint32_t lastGoodMs_ = 0;
  float distance_ = -1, error_ = 0;
};
