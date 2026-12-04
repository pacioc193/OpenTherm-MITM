#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// Dual BTHome v2 advertising payload builders (Service Data UUID 0xFCD2, unencrypted).
// Portable between ESP32 and XIAO nRF52840.
// Strictly broadcasts REAL sensors supported by EMOS 2801-OT + Immergas VICTRIX 24 TT ErP.
// Both Packet A and Packet B are 18 bytes (identical AD length for Adafruit BLEAdvertising).
//
// Packet A (Temperatures, 18 bytes):
//   0x00 = packet_id (uint8)
//   0x02 = temperature (sint16, 0.01 C) x5 -> boilerTemp, dhwTemp, roomTemp, tSet, roomSetpoint
//
// Packet B (Boiler State & Diagnostics, 18 bytes):
//   0x00 = packet_id (uint8)
//   0x01 = battery % (uint8)
//   0x0F = generic boolean -> chActive
//   0x10 = power boolean   -> dhwActive
//   0x1D = heat boolean    -> flameOn
//   0x26 = problem boolean -> fault
//   0x2E = humidity/pct    -> modulation % (0..100)
//   0x3D = count (uint16)  -> faultCode (OEM error code)

static inline size_t buildBTHomeTemps(uint8_t* out,
                                      size_t maxLen,
                                      uint8_t packetId,
                                      const BoilerCache& c) {
  if (maxLen < 18) return 0;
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

  return i;
}

static inline size_t buildBTHomeBoiler(uint8_t* out,
                                       size_t maxLen,
                                       uint8_t packetId,
                                       uint8_t batteryPct,
                                       const BoilerCache& c) {
  if (maxLen < 18) return 0;
  size_t i = 0;

  out[i++] = 0x40; // BTHome v2, unencrypted
  out[i++] = 0x00;
  out[i++] = packetId;

  out[i++] = 0x01; // battery %
  out[i++] = batteryPct;

  out[i++] = 0x0F; // CH active
  out[i++] = c.chActive ? 1 : 0;

  out[i++] = 0x10; // DHW active
  out[i++] = c.dhwActive ? 1 : 0;

  out[i++] = 0x1D; // Flame ON (BTHome v2: heat)
  out[i++] = c.flameOn ? 1 : 0;

  out[i++] = 0x26; // Fault / Problem (BTHome v2: problem)
  out[i++] = c.fault ? 1 : 0;

  out[i++] = 0x2E; // Modulation % (0..100)
  uint8_t modPct = (c.modulation < 0.0f) ? 0 : (c.modulation > 100.0f ? 100 : (uint8_t)(c.modulation + 0.5f));
  out[i++] = modPct;

  out[i++] = 0x3D; // OEM Fault Code (uint16)
  out[i++] = c.faultCode;
  out[i++] = 0x00;

  return i;
}
