#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// 3-packet BTHome v2 advertising payload builders (Service Data UUID 0xFCD2, unencrypted).
// Strictly broadcasts REAL sensors supported by EMOS 2801-OT + Immergas VICTRIX 24 TT ErP.
// Each packet is <= 24 bytes (<= 31 bytes BLE AD total).
//
// Packet 1 (TEMPS, 24 bytes):
//   0x00 = packet_id (uint8)
//   0x02 = temperature (sint16, 0.01 C) x6 -> boilerTemp, dhwTemp, roomTemp, tSet, roomSetpoint, dhwSetpoint
//   0x0C = voltage (uint16, 0.001 V)      -> XIAO VDD supply voltage (V)
//
// Packet 2 (BOILER, 24 bytes):
//   0x00 = packet_id (uint8)
//   0x01 = battery % (uint8)
//   0x0B = power (uint24, 0.01 W)         -> estimated burner power (24kW * mod% when flameOn)
//   0x0F = generic boolean                -> chActive
//   0x10 = power boolean                  -> dhwActive
//   0x1D = heat boolean                   -> flameOn
//   0x26 = problem boolean                -> fault
//   0x2E = humidity/pct #1                -> modulation % (0..100)
//   0x2E = humidity/pct #2                -> ID 014 MaxMod % (0..100)
//   0x43 = current (uint16, 0.001 A)      -> ID 036 flame current (uA displayed as A)
//
// Packet 3 (COUNTS, 22 bytes):
//   0x00 = packet_id (uint8)
//   0x09 = count (uint8, unitless) x3     -> ID 005 faultCode, ID 013 FHB last fault, ID 139 ignition counter
//   0x16 = connectivity boolean           -> cmdActive (MITM override active)
//   0x2F = moisture (uint8, %)            -> ID 077 Immergas requested modulation %
//   0x3D = count (uint16, unitless) x3    -> ID 035 fan setpoint RPM (Hz x 60), ID 085 fan actual RPM, ID 142 burner counter
//
// Packet 4 (EXTRA, 6 bytes):
//   0x00 = packet_id (uint8)
//   0x08 = dew point (sint16, 0.01 C)     -> ID 033 exhaust (flue) temperature
//   Every packet uses object types no other packet uses: Home Assistant keys BTHome entities by
//   type + position, so a type shared across packets would make two values fight over one entity.
//
// A packet is only broadcast once every Data ID it carries has been received since boot
// (or 60 s after the first OpenTherm data as a fallback), so Home Assistant never sees boot-time zeros.

static inline bool bthomeIdsSeen(const BoilerCache& c, const uint8_t* ids, size_t n, uint32_t nowMs) {
  if (c.firstDataMs == 0) return false;
  bool all = true;
  for (size_t k = 0; k < n; k++) if (!c.seen(ids[k])) { all = false; break; }
  return all || (nowMs - c.firstDataMs >= 60000UL);
}

// slot: 0 = TEMPS, 1 = BOILER, 2 = COUNTS, 3 = EXTRA
static inline bool bthomeSlotReady(uint8_t slot, const BoilerCache& c, uint32_t nowMs) {
  static const uint8_t TEMPS_IDS[]  = { OT_ID_BOILER_TEMP, OT_ID_DHW_TEMP, OT_ID_ROOM_TEMP,
                                        OT_ID_TSET, OT_ID_ROOM_SETPOINT, OT_ID_DHW_SETPOINT };
  static const uint8_t BOILER_IDS[] = { OT_ID_STATUS, OT_ID_REL_MOD_LEVEL, OT_ID_MAX_REL_MOD, OT_ID_FLAME_CURRENT };
  static const uint8_t COUNTS_IDS[] = { OT_ID_FAULT_FLAGS, OT_ID_FHB_ENTRY, OT_ID_OEM_IGNITIONS, OT_ID_OEM_BURNER,
                                        OT_ID_MOD_REQ, OT_ID_FAN_SPEED, OT_ID_FAN_RPM };
  static const uint8_t EXTRA_IDS[]  = { OT_ID_EXHAUST_TEMP };
  if (slot == 0) return bthomeIdsSeen(c, TEMPS_IDS,  sizeof(TEMPS_IDS),  nowMs);
  if (slot == 1) return bthomeIdsSeen(c, BOILER_IDS, sizeof(BOILER_IDS), nowMs);
  if (slot == 2) return bthomeIdsSeen(c, COUNTS_IDS, sizeof(COUNTS_IDS), nowMs);
  return bthomeIdsSeen(c, EXTRA_IDS, sizeof(EXTRA_IDS), nowMs);
}

static inline size_t buildBTHomeTemps(uint8_t* out,
                                      size_t maxLen,
                                      uint8_t packetId,
                                      const BoilerCache& c,
                                      uint32_t vddMv = 3300UL) {
  if (maxLen < 24) return 0;
  size_t i = 0;

  out[i++] = 0x40; // BTHome v2, unencrypted
  out[i++] = 0x00;
  out[i++] = packetId;

  auto putTemp = [&](float tempC) {
    int16_t v = (int16_t)(tempC * 100.0f);
    out[i++] = 0x02;
    out[i++] = (uint8_t)(v & 0xFF);
    out[i++] = (uint8_t)((v >> 8) & 0xFF);
  };
  putTemp(c.boilerTemp);
  putTemp(c.dhwTemp);
  putTemp(c.roomTemp);
  putTemp(c.tSet);
  putTemp(c.roomSetpoint);
  putTemp(c.dhwSetpoint);

  uint16_t v = (vddMv > 65535UL) ? 65535U : (uint16_t)vddMv;
  out[i++] = 0x0C; // voltage (0.001 V)
  out[i++] = (uint8_t)(v & 0xFF);
  out[i++] = (uint8_t)((v >> 8) & 0xFF);

  return i;
}

static inline size_t buildBTHomeBoiler(uint8_t* out,
                                       size_t maxLen,
                                       uint8_t packetId,
                                       uint8_t batteryPct,
                                       const BoilerCache& c) {
  if (maxLen < 24) return 0;
  size_t i = 0;

  out[i++] = 0x40; // BTHome v2, unencrypted
  out[i++] = 0x00;
  out[i++] = packetId;

  out[i++] = 0x01; // battery %
  out[i++] = batteryPct;

  uint8_t modPct = (c.modulation < 0.0f) ? 0 : (c.modulation > 100.0f ? 100 : (uint8_t)(c.modulation + 0.5f));
  uint32_t pwrW100 = c.flameOn ? ((uint32_t)modPct * 24000UL) : 0UL;
  out[i++] = 0x0B; // power (uint24, 0.01 W)
  out[i++] = (uint8_t)(pwrW100 & 0xFF);
  out[i++] = (uint8_t)((pwrW100 >> 8) & 0xFF);
  out[i++] = (uint8_t)((pwrW100 >> 16) & 0xFF);

  out[i++] = 0x0F; // CH active
  out[i++] = c.chActive ? 1 : 0;

  out[i++] = 0x10; // DHW active
  out[i++] = c.dhwActive ? 1 : 0;

  out[i++] = 0x1D; // Flame ON (BTHome v2: heat)
  out[i++] = c.flameOn ? 1 : 0;

  out[i++] = 0x26; // Fault / Problem (BTHome v2: problem)
  out[i++] = c.fault ? 1 : 0;

  out[i++] = 0x2E; // Modulation % (0..100)
  out[i++] = modPct;

  uint8_t maxModPct = (c.maxModulation < 0.0f) ? 0 : (c.maxModulation > 100.0f ? 100 : (uint8_t)(c.maxModulation + 0.5f));
  out[i++] = 0x2E; // MaxMod % (0..100)
  out[i++] = maxModPct;

  out[i++] = 0x43; // ID 036 flame current (uint16, 0.001 A)
  uint16_t fc = (c.flameCurrent < 0.0f) ? 0 : (c.flameCurrent > 65.535f ? 65535U : (uint16_t)(c.flameCurrent * 1000.0f + 0.5f));
  out[i++] = (uint8_t)(fc & 0xFF);
  out[i++] = (uint8_t)((fc >> 8) & 0xFF);

  return i;
}

static inline size_t buildBTHomeCounts(uint8_t* out,
                                       size_t maxLen,
                                       uint8_t packetId,
                                       const BoilerCache& c,
                                       bool cmdActive) {
  if (maxLen < 22) return 0;
  size_t i = 0;

  out[i++] = 0x40; // BTHome v2, unencrypted
  out[i++] = 0x00;
  out[i++] = packetId;

  auto putCount8 = [&](uint8_t val) {
    out[i++] = 0x09;
    out[i++] = val;
  };
  putCount8(c.faultCode);
  putCount8(c.fhbLastFault);
  putCount8(c.oemIgnitions);

  out[i++] = 0x16; // connectivity boolean -> MITM Override Active
  out[i++] = cmdActive ? 1 : 0;

  float mr = c.modRequest;
  out[i++] = 0x2F; // moisture % -> ID 077 requested modulation %
  out[i++] = (mr < 0.0f) ? 0 : (mr > 100.0f ? 100 : (uint8_t)(mr + 0.5f));

  auto putCount16 = [&](uint16_t val) {
    out[i++] = 0x3D;
    out[i++] = (uint8_t)(val & 0xFF);
    out[i++] = (uint8_t)((val >> 8) & 0xFF);
  };
  putCount16(c.fanSetRpm);
  putCount16(c.fanRpm);
  putCount16(c.oemBurnerCnt);

  return i;
}

static inline size_t buildBTHomeExtra(uint8_t* out,
                                      size_t maxLen,
                                      uint8_t packetId,
                                      const BoilerCache& c) {
  if (maxLen < 6) return 0;
  size_t i = 0;
  out[i++] = 0x40; // BTHome v2, unencrypted
  out[i++] = 0x00;
  out[i++] = packetId;
  int16_t v = (int16_t)(c.exhaustTemp * 100.0f);
  out[i++] = 0x08; // dew point (sint16, 0.01 C) -> ID 033 exhaust temperature
  out[i++] = (uint8_t)(v & 0xFF);
  out[i++] = (uint8_t)((v >> 8) & 0xFF);
  return i;
}
