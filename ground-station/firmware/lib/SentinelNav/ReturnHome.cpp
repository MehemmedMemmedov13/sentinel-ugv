// Return-home state machine  --  UNTESTED ON HARDWARE
// Mirrors sentinel_command/sim/return_home.py line by line.
#include "ReturnHome.h"

#include <math.h>

namespace {
constexpr double EARTH_R_M = 6371008.8;
constexpr double DEG = M_PI / 180.0;

int16_t clampCmd(float v) {
  if (v > 1000) return 1000;
  if (v < -1000) return -1000;
  return static_cast<int16_t>(lroundf(v));
}
}  // namespace

double ReturnHome::haversineM(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = lat1 * DEG, p2 = lat2 * DEG;
  const double dp = p2 - p1, dl = (lon2 - lon1) * DEG;
  const double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2 * EARTH_R_M * asin(fmin(1.0, sqrt(a)));
}

double ReturnHome::bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = lat1 * DEG, p2 = lat2 * DEG, dl = (lon2 - lon1) * DEG;
  const double y = sin(dl) * cos(p2);
  const double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double b = atan2(y, x) / DEG;
  b = fmod(b, 360.0);
  return b < 0 ? b + 360.0 : b;
}

float ReturnHome::wrap180(float deg) {
  float d = fmodf(deg + 180.0f, 360.0f);
  if (d < 0) d += 360.0f;
  d -= 180.0f;
  return d == -180.0f ? 180.0f : d;
}

void ReturnHome::start(uint32_t nowMs) {
  state_ = ALIGN;
  nFixes_ = nextFix_ = inside_ = 0;
  haveLastFixMs_ = false;
  lastGoodMs_ = nowMs;
  distance_ = -1;
  error_ = 0;
}

void ReturnHome::update(const RthInput& in, int16_t& left, int16_t& right) {
  left = right = 0;
  if (!active()) return;
#ifndef NAV_SIM_ALLOW_RTH
  if (in.navSimulated) return abort(ABORT_SIMULATED, left, right);
#endif
  if (in.obstacle) return abort(ABORT_OBSTACLE, left, right);
  if (!in.headingValid || !in.compassOk) return abort(ABORT_NO_COMPASS, left, right);

  const bool newFix = in.hasFixTime && (!haveLastFixMs_ || in.fixMs != lastFixMs_);
  if (newFix) {
    haveLastFixMs_ = true;
    lastFixMs_ = in.fixMs;
    if (in.fixValid) {
      if (in.sats < RTH_MIN_SATS || in.hdop < 0 || in.hdop > RTH_MAX_HDOP)
        return abort(ABORT_WEAK_FIX, left, right);
      fixLat_[nextFix_] = in.lat;
      fixLon_[nextFix_] = in.lon;
      nextFix_ = (nextFix_ + 1) % RTH_AVG_FIXES;
      if (nFixes_ < RTH_AVG_FIXES) nFixes_++;
      lastGoodMs_ = in.fixMs;
    }
  }
  if (in.nowMs - lastGoodMs_ > static_cast<uint32_t>(RTH_FIX_TIMEOUT_S * 1000))
    return abort(ABORT_NO_FIX, left, right);
  if (!in.homeSet) return abort(ABORT_NO_FIX, left, right);
  if (nFixes_ == 0) return;                                   // waiting for the first fix

  double gLat = 0, gLon = 0;                                  // guidance = mean of last N fixes
  for (uint8_t i = 0; i < nFixes_; ++i) {
    gLat += fixLat_[i];
    gLon += fixLon_[i];
  }
  gLat /= nFixes_;
  gLon /= nFixes_;
  distance_ = static_cast<float>(haversineM(gLat, gLon, in.homeLat, in.homeLon));
  const float bearing = static_cast<float>(bearingDeg(gLat, gLon, in.homeLat, in.homeLon));
  const float err = wrap180(bearing - in.headingDeg);
  error_ = err;

  if (newFix && in.fixValid) {
    inside_ = distance_ <= RTH_ARRIVE_M ? inside_ + 1 : 0;
    if (inside_ >= RTH_ARRIVE_CONSECUTIVE) {
      state_ = ARRIVED;                                       // stop and hold until a new command
      return;
    }
  }
  if (state_ == ALIGN) {
    if (fabsf(err) >= RTH_ALIGN_DEG) {
      const int16_t turn = err > 0 ? RTH_TURN_CMD : -RTH_TURN_CMD;   // err > 0: home clockwise -> right
      left = turn;
      right = -turn;
      return;
    }
    state_ = DRIVE;
  }
  if (fabsf(err) > RTH_REALIGN_DEG) {
    state_ = ALIGN;
    return;
  }
  const float steer = RTH_KP * err;
  left = clampCmd(RTH_DRIVE_CMD + steer);
  right = clampCmd(RTH_DRIVE_CMD - steer);
}
