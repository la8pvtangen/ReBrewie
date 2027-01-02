#pragma once
#include <stdint.h>

// Offline R1 qualification policy. The 1 s raw freshness limit uses the existing
// status period; the 4 s settled-level window uses the existing sparge settling
// interval. Neither is asserted to be calibrated to real hardware.
struct RBPressureQuality {
  static const uint32_t RawMaxAgeMs = 1000;
  static const uint32_t LevelMaxAgeMs = 4000;
  bool rawSeen = false, transportFailed = false;
  bool stationary = false, levelSeen = false;
  bool lastSettledEnough = false;
  uint32_t rawAt = 0, levelAt = 0, stationaryAt = 0;

  bool observePump(bool stopped, uint32_t now) {
    if (stationary == stopped) return false;
    stationary = stopped;
    stationaryAt = now;
    levelSeen = false;
    return true;
  }
  void failed() {
    transportFailed = true;
    levelSeen = false;
    lastSettledEnough = false;
  }
  void rawAccepted(uint32_t now) {
    if (!rawFresh(now)) { levelSeen = false; lastSettledEnough = false; }
    rawSeen = true;
    rawAt = now;
    transportFailed = false;
  }
  void levelAccepted(uint32_t now, float liters) {
    if (!stationary) return;
    levelSeen = true;
    levelAt = now;
    lastSettledEnough = liters >= 2.0f;
  }
  bool rawFresh(uint32_t now) const {
    return rawSeen && !transportFailed && uint32_t(now - rawAt) <= RawMaxAgeMs;
  }
  bool levelFresh(uint32_t now) const {
    return stationary && levelSeen && rawFresh(now) &&
           uint32_t(now - levelAt) <= LevelMaxAgeMs;
  }
  bool settleExpired(uint32_t now) const {
    return stationary && uint32_t(now - stationaryAt) > LevelMaxAgeMs && !levelFresh(now);
  }
  void reset() { *this = RBPressureQuality(); }
};

enum RBProcessFault : uint8_t {
  RB_PROCESS_OVERCURRENT = 1U << 0, // E210
  RB_PROCESS_PRESSURE = 1U << 1,    // E118
  RB_PROCESS_LOW_WATER = 1U << 2,   // E011 (no water detected)
  RB_PROCESS_MASH_DRY = 1U << 3,    // E220
  RB_PROCESS_BOIL_DRY = 1U << 4     // E221
};
