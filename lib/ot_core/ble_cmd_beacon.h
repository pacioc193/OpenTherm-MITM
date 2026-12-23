#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// Portable BLE Command Beacon receiver for Shelly Gen3 BLE.advertiseOnce().
// Manufacturer Specific Data (Company ID 0xFFFF little-endian) + 10-byte payload:
//   [0..1] Company ID: 0xFF, 0xFF
//   [2..3] Magic:      'O' (0x4F), 'T' (0x54)
//   [4]    seq:        1..255 rolling sequence counter (deduplicates repeated 3s beacons)
//   [5]    mode:       0=fake, 1=mirror, 2=mitm, 0xFF=keep
//   [6]    flags:      bit0=chOn, bit1=dhwOn, bit2=overrideDhwSet, bit3=clearOverride
//   [7]    tSet_x2:    TSet * 2 (0.5 C steps, e.g. 100 = 50.0 C); capped to OT_CH_SAFE_MAX (65 C)
//   [8]    maxMod:     0..100 %
//   [9]    wd_min:     watchdog timeout in minutes (0 = disable MITM override)
//   [10]   dhwSet:     DHW setpoint in C (used if flags bit2 is set or 30..65)
//   [11]   crc8:       XOR of bytes [2..10] ^ 0xA5

static const uint16_t OT_BEACON_COMPANY_ID = 0xFFFF;

static inline uint8_t otBeaconCrc(const uint8_t* p9) {
  uint8_t c = 0xA5;
  for (int i = 0; i < 9; i++) c ^= p9[i];
  return c;
}

// Reception statistics (diagnostics only, never used by the control path). The Shelly raises seq by
// exactly 1 per burst, 1..254, then wraps to 1; a script restart also begins again from 1.
struct OtBeaconStats {
  uint32_t rx       = 0; // distinct bursts received
  uint32_t lost     = 0; // bursts missing between two received ones
  uint32_t resync   = 0; // jumps too large to be losses (sender restarted)
  uint32_t lastMs   = 0;
  uint32_t maxGapMs = 0; // longest time without a new burst
  uint8_t  lastSeq  = 0;
};

static const uint32_t OT_BEACON_MAX_MISSING = 30;

// Call once per NEW burst (when otApplyBleBeacon() returned true).
static inline void otCountBeacon(OtBeaconStats& s, uint8_t seq, uint32_t nowMs) {
  if (s.rx > 0) {
    uint32_t missing = ((uint32_t)seq + 254U - s.lastSeq + 253U) % 254U;
    if (missing <= OT_BEACON_MAX_MISSING) s.lost += missing;
    else s.resync++;
    uint32_t gap = nowMs - s.lastMs;
    if (gap > s.maxGapMs) s.maxGapMs = gap;
  }
  s.rx++;
  s.lastSeq = seq;
  s.lastMs  = nowMs;
}

// Expects manufacturer data INCLUDING the 2-byte Company ID (total >= 12 bytes).
// Updates lastSeq on new valid command and applies it to OpenThermMitm.
static inline bool otApplyBleBeacon(OpenThermMitm& mitm,
                                    const uint8_t* mfgData,
                                    size_t len,
                                    uint8_t& lastSeq,
                                    uint32_t nowMs) {
  if (!mfgData || len < 12) return false;
  if (mfgData[0] != 0xFF || mfgData[1] != 0xFF) return false;
  if (mfgData[2] != 'O'  || mfgData[3] != 'T')  return false;

  const uint8_t* p = mfgData + 2; // 10-byte payload starting at 'O'
  if (otBeaconCrc(p) != p[9]) return false;

  uint8_t seq = p[2];
  if (seq != 0 && seq == lastSeq) return false; // Duplicate of same beacon burst
  lastSeq = seq;

  uint8_t mode   = p[3];
  uint8_t flags  = p[4];
  float   tSet   = p[5] * 0.5f;
  uint8_t maxMod = p[6];
  uint8_t wdMin  = p[7];
  uint8_t dhwSet = p[8];

  if (mode <= MODE_MITM) {
    mitm.setMode((MitmMode)mode);
  }
  if (flags & 0x08) {
    mitm.cmd.active = false;
    return true;
  }

  mitm.cmd.chEnable  = (flags & 0x01) != 0;
  mitm.cmd.dhwEnable = (flags & 0x02) != 0;
  mitm.cmd.tSet      = otSafeFlow(tSet); // child-safety cap, see OT_CH_SAFE_MAX in opentherm_mitm.h
  mitm.cmd.maxMod    = (maxMod <= 100) ? (float)maxMod : 100.0f;
  // DHW setpoint: taken from byte [10] when bit2 is set or the value is a plausible setpoint.
  // Otherwise the current (persisted, default 45 C) value stays. The boiler-reported value in
  // cache.dhwSetpoint is never touched here: the MITM writes ID 56 until the boiler reports it.
  if ((flags & 0x04) || (dhwSet >= 30 && dhwSet <= 65)) {
    mitm.cmd.overrideDhwSet = true;
    mitm.cmd.dhwSetpoint    = (float)dhwSet;
  }
  if (wdMin > 0) {
    mitm.cmd.active    = true;
    mitm.cmd.expiresMs = nowMs + (uint32_t)wdMin * 60000UL;
  } else {
    mitm.cmd.active = false;
  }
  return true;
}
