#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// 3-packet BTHome v2 advertising payload builders (Service Data UUID 0xFCD2, unencrypted).
// Strictly broadcasts REAL sensors supported by EMOS 2801-OT + Immergas VICTRIX 24 TT ErP
// with ZERO fake units. Every packet is identically 24 bytes (31 bytes BLE AD total).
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
// Packet 3 (COUNTS, 24 bytes):
//   0x00 = packet_id (uint8)
//   0x09 = count (uint8, unitless) x5     -> ID 005 faultCode, ID 013 FHB, ID 035 fanSetHz, ID 035 fanActualHz, ID 003 memberId
//   0x16 = connectivity boolean           -> cmdActive (MITM override active)
//   0x3D = count (uint16, unitless) x3    -> ID 077 OEM77, ID 085 OEM85, ID 101 OEM101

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
  if (maxLen < 24) return 0;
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
  putCount8(c.fanSetHz);
  putCount8(c.fanActualHz);
  putCount8((uint8_t)(c.slaveConfig & 0xFFU));

  out[i++] = 0x16; // connectivity boolean -> MITM Override Active
  out[i++] = cmdActive ? 1 : 0;

  auto putCount16 = [&](uint16_t val) {
    out[i++] = 0x3D;
    out[i++] = (uint8_t)(val & 0xFF);
    out[i++] = (uint8_t)((val >> 8) & 0xFF);
  };
  putCount16(c.oem77);
  putCount16(c.oem85);
  putCount16(c.oem101);

  return i;
}
