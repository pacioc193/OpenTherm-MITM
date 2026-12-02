#pragma once

#include <stdint.h>
#include <stddef.h>
#include "opentherm_mitm.h"

// BTHome v2 advertising payload builder (Service Data UUID 0xFCD2, unencrypted).
// Ready for Shelly BLU Gateway Gen3 (Step 5).
// Object IDs MUST be ordered from lowest to highest per BTHome v2 spec:
//   0x00 = packet_id (uint8)
//   0x01 = battery % (uint8)
//   0x02 = temperature (sint16, 0.01 C)  -> boilerTemp, returnTemp, dhwTemp
//   0x0F = generic boolean (uint8)       -> flameOn
//   0x2E = humidity/percent (uint8)      -> modulation % (or custom count)

static inline size_t buildBTHomeV2(uint8_t* out,
                                   size_t maxLen,
                                   uint8_t packetId,
                                   uint8_t batteryPct,
                                   const BoilerCache& c) {
  if (maxLen < 20) return 0;
  size_t i = 0;

  // BTHome v2 header: 0x40 = v2, unencrypted, regular interval
  out[i++] = 0x40;

  // 0x00: packet id
  out[i++] = 0x00;
  out[i++] = packetId;

  // 0x01: battery %
  out[i++] = 0x01;
  out[i++] = batteryPct;

  // 0x02: temperatures (little-endian, 0.01 C)
  auto putTemp = [&](float tempC) {
    int16_t v = (int16_t)(tempC * 100.0f);
    out[i++] = 0x02;
    out[i++] = (uint8_t)(v & 0xFF);
    out[i++] = (uint8_t)((v >> 8) & 0xFF);
  };
  putTemp(c.boilerTemp);
  putTemp(c.returnTemp);
  putTemp(c.dhwTemp);
  putTemp(c.roomTemp);

  // 0x0F: flame active (boolean)
  out[i++] = 0x0F;
  out[i++] = c.flameOn ? 1 : 0;

  return i;
}
