#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// 4-packet BTHome v2 advertising payload builders (Service Data UUID 0xFCD2, unencrypted).
// Strictly broadcasts REAL sensors supported by EMOS 2801-OT + Immergas VICTRIX 24 TT ErP.
// Every packet is identically 21 bytes (28 bytes BLE AD total) with zero cross-packet sensor overlap.
//
// Packet 1 (TEMPS, 21 bytes):
//   0x00 = packet_id (uint8)
//   0x02 = temperature (sint16, 0.01 C) x6 -> boilerTemp, dhwTemp, roomTemp, tSet, roomSetpoint, dhwSetpoint
//
// Packet 2 (BOILER, 21 bytes):
//   0x00 = packet_id (uint8)
//   0x01 = battery % (uint8)
//   0x0F = generic boolean -> chActive
//   0x10 = power boolean   -> dhwActive
//   0x1D = heat boolean    -> flameOn
//   0x26 = problem boolean -> fault
//   0x2E = humidity/pct    -> modulation % (0..100)
//   0x3D = count (uint16)  -> faultCode (OEM error code)
//   0x43 = current (u16, 0.001 A) -> ID 036 burner flame ionization current (uA displayed as A)
//
// Packet 3 (EXTRA, 21 bytes):
//   0x00 = packet_id (uint8)
//   0x0B = power (uint24, 0.01 W)    -> estimated burner power (24kW * mod% when flameOn)
//   0x3F = rotation (sint16, 0.1)   -> ID 035 fan setpoint Hz
//   0x44 = speed (uint16, 0.01)     -> ID 035 fan actual Hz
//   0x46 = uv_index (uint8, 0.1)    -> mode * 1.0 + cmdActive * 0.1 (e.g. 2.1 = MITM active)
//   0x4A = voltage #1 (u16, 0.1 V)  -> XIAO VDD supply voltage (V)
//   0x4A = voltage #2 (u16, 0.1 V)  -> ID 014 MaxMod (%)
//
// Packet 4 (OEM, 21 bytes):
//   0x00 = packet_id (uint8)
//   0x40 = distance_mm (uint16) x6  -> ID 013 FHB fault, ID 077, ID 085, ID 101, ID 003 SlaveCfg, Uptime min

static inline size_t buildBTHomeTemps(uint8_t* out,
                                      size_t maxLen,
                                      uint8_t packetId,
                                      const BoilerCache& c) {
  if (maxLen < 21) return 0;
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

  return i;
}

static inline size_t buildBTHomeBoiler(uint8_t* out,
                                       size_t maxLen,
                                       uint8_t packetId,
                                       uint8_t batteryPct,
                                       const BoilerCache& c) {
  if (maxLen < 21) return 0;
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

  out[i++] = 0x43; // ID 036 flame current (uint16, 0.001 A)
  uint16_t fc = (c.flameCurrent < 0.0f) ? 0 : (c.flameCurrent > 65.535f ? 65535U : (uint16_t)(c.flameCurrent * 1000.0f + 0.5f));
  out[i++] = (uint8_t)(fc & 0xFF);
  out[i++] = (uint8_t)((fc >> 8) & 0xFF);

  return i;
}

static inline size_t buildBTHomeExtra(uint8_t* out,
                                      size_t maxLen,
                                      uint8_t packetId,
                                      const BoilerCache& c,
                                      uint8_t mode,
                                      bool cmdActive,
                                      uint32_t vddMv) {
  if (maxLen < 21) return 0;
  size_t i = 0;

  out[i++] = 0x40;
  out[i++] = 0x00;
  out[i++] = packetId;

  // 0x0B: power (uint24, 0.01 W) -> estimated burner power (24kW * mod%)
  uint8_t modPct = (c.modulation < 0.0f) ? 0 : (c.modulation > 100.0f ? 100 : (uint8_t)(c.modulation + 0.5f));
  uint32_t pwrW100 = c.flameOn ? ((uint32_t)modPct * 24000UL) : 0UL;
  out[i++] = 0x0B;
  out[i++] = (uint8_t)(pwrW100 & 0xFF);
  out[i++] = (uint8_t)((pwrW100 >> 8) & 0xFF);
  out[i++] = (uint8_t)((pwrW100 >> 16) & 0xFF);

  // 0x3F: rotation (sint16, 0.1) -> ID 035 fan setpoint Hz
  int16_t fanSet = (int16_t)((uint16_t)c.fanSetHz * 10U);
  out[i++] = 0x3F;
  out[i++] = (uint8_t)(fanSet & 0xFF);
  out[i++] = (uint8_t)((fanSet >> 8) & 0xFF);

  // 0x44: speed (uint16, 0.01) -> ID 035 fan actual Hz
  uint16_t fanAct = (uint16_t)c.fanActualHz * 100U;
  out[i++] = 0x44;
  out[i++] = (uint8_t)(fanAct & 0xFF);
  out[i++] = (uint8_t)((fanAct >> 8) & 0xFF);

  // 0x46: uv_index (uint8, 0.1) -> mode * 1.0 + cmdActive * 0.1
  out[i++] = 0x46;
  out[i++] = (uint8_t)(mode * 10U + (cmdActive ? 1U : 0U));

  // 0x4A #1: voltage (uint16, 0.1 V) -> XIAO VDD supply (V)
  uint16_t vddDeciV = (uint16_t)((vddMv + 50UL) / 100UL);
  out[i++] = 0x4A;
  out[i++] = (uint8_t)(vddDeciV & 0xFF);
  out[i++] = (uint8_t)((vddDeciV >> 8) & 0xFF);

  // 0x4A #2: voltage (uint16, 0.1 V) -> ID 014 MaxMod (%)
  uint16_t mm = (c.maxModulation < 0.0f) ? 0 : (c.maxModulation > 100.0f ? 1000U : (uint16_t)(c.maxModulation * 10.0f + 0.5f));
  out[i++] = 0x4A;
  out[i++] = (uint8_t)(mm & 0xFF);
  out[i++] = (uint8_t)((mm >> 8) & 0xFF);

  return i;
}

static inline size_t buildBTHomeOem(uint8_t* out,
                                    size_t maxLen,
                                    uint8_t packetId,
                                    const BoilerCache& c,
                                    uint16_t uptimeMin) {
  if (maxLen < 21) return 0;
  size_t i = 0;

  out[i++] = 0x40;
  out[i++] = 0x00;
  out[i++] = packetId;

  auto putDist = [&](uint16_t val) {
    out[i++] = 0x40;
    out[i++] = (uint8_t)(val & 0xFF);
    out[i++] = (uint8_t)((val >> 8) & 0xFF);
  };
  putDist((uint16_t)c.fhbLastFault);
  putDist(c.oem77);
  putDist(c.oem85);
  putDist(c.oem101);
  putDist(c.slaveConfig);
  putDist(uptimeMin);

  return i;
}
