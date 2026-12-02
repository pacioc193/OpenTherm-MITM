#pragma once

#include <stdint.h>
#include "opentherm_frame.h"
#include "opentherm_phy.h"

// Operating modes across the project roadmap:
//   MODE_FAKE_BOILER (Step 1): Emulate a boiler on the bench to test EMOS thermostat
//   MODE_MIRROR      (Step 3): Transparent passthrough + sniff real boiler traffic
//   MODE_MITM        (Step 4): Override CH enable / flow temp from Shelly or BLE GATT
enum MitmMode : uint8_t {
  MODE_FAKE_BOILER = 0,
  MODE_MIRROR      = 1,
  MODE_MITM        = 2,
};

struct OpenThermPins {
  bool     (*readThermostatTx)();
  void     (*writeBoilerTx)(bool level);
  bool     (*readBoilerRx)();
  void     (*writeThermostatRx)(bool level); // open-drain: true = release, false = pull low
  uint32_t (*microsNow)();
  void     (*delayUs)(uint32_t us);
};

struct BoilerCache {
  bool     chActive       = false;
  bool     dhwActive      = false;
  bool     flameOn        = false;
  bool     fault          = false;
  float    tSet           = 45.0f; // Requested flow temp (C)
  float    boilerTemp     = 42.5f; // Flow temp (C)
  float    returnTemp     = 36.0f; // Return temp (C)
  float    dhwTemp        = 48.0f; // Hot water temp (C)
  float    dhwSetpoint    = 50.0f;
  float    modulation     = 25.0f; // Burner %
  float    pressure       = 1.4f;  // Bar
  uint32_t lastThermFrame = 0;
  uint32_t lastBoilFrame  = 0;
};

struct RemoteCommand {
  bool     active     = false;
  bool     chEnable   = false;
  bool     dhwEnable  = true;
  float    tSet       = 45.0f;
  uint32_t expiresMs  = 0;     // Watchdog deadline (millis)
};

struct OpenThermMitm {
  OpenThermPins pins;
  MitmMode      mode = MODE_FAKE_BOILER;
  ManchesterRx  thermRx;
  ManchesterRx  boilerRx;
  BoilerCache   cache;
  RemoteCommand cmd;

  volatile uint32_t thermostatEdges = 0;
  volatile uint32_t boilerEdges     = 0;

  // Polarity flags (adjust if a line is inverted on the real boiler)
  bool thermTxInvert   = false;
  bool boilerRxInvert  = false;
  bool thermRxIdleHigh = true;  // Pin 4 of EL 357N has pull-up 392 -> idle HIGH
  bool boilerTxIdleHi  = false; // :L7 base idle LOW

  void start() {
    thermRx.invert  = thermTxInvert;
    boilerRx.invert = boilerRxInvert;
    pins.writeBoilerTx(boilerTxIdleHi);
    pins.writeThermostatRx(thermRxIdleHigh);
  }

  void setMode(MitmMode m) {
    mode = m;
    thermRx.reset();
    boilerRx.reset();
    pins.writeBoilerTx(boilerTxIdleHi);
    pins.writeThermostatRx(thermRxIdleHigh);
  }

  void setRemoteCommand(bool chOn, float flowTemp, uint32_t watchdogSec, uint32_t nowMs) {
    cmd.active    = true;
    cmd.chEnable  = chOn;
    cmd.tSet      = flowTemp;
    cmd.expiresMs = nowMs + watchdogSec * 1000UL;
  }

  // Call from GPIO CHANGE ISR on PIN_THERM_TX
  void onThermostatTxChange() {
    bool lvl = pins.readThermostatTx();
    thermostatEdges++;
    if (mode == MODE_MIRROR) {
      pins.writeBoilerTx(lvl);
    }
    thermRx.onEdge(lvl, pins.microsNow());
  }

  // Call from GPIO CHANGE ISR on PIN_BOILER_RX
  void onBoilerRxChange() {
    bool lvl = pins.readBoilerRx();
    boilerEdges++;
    if (mode == MODE_MIRROR) {
      pins.writeThermostatRx(lvl);
    }
    boilerRx.onEdge(lvl, pins.microsNow());
  }

  // Build a realistic simulated Immergas Victrix 24 TT reply for bench testing
  uint32_t buildFakeBoilerReply(const OpenThermFrame& req) {
    switch (req.id) {
      case OT_ID_STATUS: {
        bool chReq  = (req.value & 0x0100) != 0;
        bool dhwReq = (req.value & 0x0200) != 0;
        cache.chActive  = chReq;
        cache.dhwActive = dhwReq;
        cache.flameOn   = chReq;
        uint16_t slaveFlags = 0;
        if (cache.chActive)  slaveFlags |= 0x0002;
        if (cache.dhwActive) slaveFlags |= 0x0004;
        if (cache.flameOn)   slaveFlags |= 0x0008;
        return otEncode(OT_MSG_READ_ACK, OT_ID_STATUS, (req.value & 0xFF00) | slaveFlags);
      }
      case OT_ID_TSET:
        cache.tSet = otToFloat(req.value);
        // Simulate flow temp tracking requested setpoint
        cache.boilerTemp = cache.chActive ? (cache.tSet - 1.5f) : 24.0f;
        cache.returnTemp = cache.chActive ? (cache.boilerTemp - 6.0f) : 23.0f;
        return otEncode(OT_MSG_WRITE_ACK, OT_ID_TSET, req.value);
      case OT_ID_SLAVE_CONFIG:
        // Bit 0: DHW present (1), Bit 1: modulating (0), Bit 5: DHW config
        return otEncode(OT_MSG_READ_ACK, OT_ID_SLAVE_CONFIG, 0x0100);
      case OT_ID_FAULT_FLAGS:
        return otEncode(OT_MSG_READ_ACK, OT_ID_FAULT_FLAGS, 0x0000);
      case OT_ID_REL_MOD_LEVEL:
        return otEncode(OT_MSG_READ_ACK, OT_ID_REL_MOD_LEVEL, otFromFloat(cache.flameOn ? cache.modulation : 0.0f));
      case OT_ID_CH_PRESSURE:
        return otEncode(OT_MSG_READ_ACK, OT_ID_CH_PRESSURE, otFromFloat(cache.pressure));
      case OT_ID_BOILER_TEMP:
        return otEncode(OT_MSG_READ_ACK, OT_ID_BOILER_TEMP, otFromFloat(cache.boilerTemp));
      case OT_ID_DHW_TEMP:
        return otEncode(OT_MSG_READ_ACK, OT_ID_DHW_TEMP, otFromFloat(cache.dhwTemp));
      case OT_ID_RETURN_TEMP:
        return otEncode(OT_MSG_READ_ACK, OT_ID_RETURN_TEMP, otFromFloat(cache.returnTemp));
      case OT_ID_DHW_BOUNDS:
        return otEncode(OT_MSG_READ_ACK, OT_ID_DHW_BOUNDS, (60 << 8) | 35); // 35..60 C
      case OT_ID_CH_BOUNDS:
        return otEncode(OT_MSG_READ_ACK, OT_ID_CH_BOUNDS, (75 << 8) | 25);  // 25..75 C
      case OT_ID_DHW_SETPOINT:
        if (req.type == OT_MSG_WRITE_DATA) {
          cache.dhwSetpoint = otToFloat(req.value);
          return otEncode(OT_MSG_WRITE_ACK, OT_ID_DHW_SETPOINT, req.value);
        }
        return otEncode(OT_MSG_READ_ACK, OT_ID_DHW_SETPOINT, otFromFloat(cache.dhwSetpoint));
      case OT_ID_MAX_CH_SETPOINT:
        return otEncode(req.type == OT_MSG_WRITE_DATA ? OT_MSG_WRITE_ACK : OT_MSG_READ_ACK,
                        OT_ID_MAX_CH_SETPOINT, otFromFloat(65.0f));
      default:
        return otEncode(OT_MSG_UNKNOWN_DATA_ID, req.id, req.value);
    }
  }

  // Update cache from real boiler responses (used in MODE_MIRROR and MODE_MITM)
  void updateCacheFromBoiler(const OpenThermFrame& rep) {
    if (!rep.parityOk) return;
    if (rep.type != OT_MSG_READ_ACK && rep.type != OT_MSG_WRITE_ACK) return;
    switch (rep.id) {
      case OT_ID_STATUS:
        cache.fault     = (rep.value & 0x0001) != 0;
        cache.chActive  = (rep.value & 0x0002) != 0;
        cache.dhwActive = (rep.value & 0x0004) != 0;
        cache.flameOn   = (rep.value & 0x0008) != 0;
        break;
      case OT_ID_REL_MOD_LEVEL: cache.modulation = otToFloat(rep.value); break;
      case OT_ID_CH_PRESSURE:   cache.pressure   = otToFloat(rep.value); break;
      case OT_ID_BOILER_TEMP:   cache.boilerTemp = otToFloat(rep.value); break;
      case OT_ID_DHW_TEMP:      cache.dhwTemp    = otToFloat(rep.value); break;
      case OT_ID_RETURN_TEMP:   cache.returnTemp = otToFloat(rep.value); break;
      default: break;
    }
  }

  // Call frequently from main loop()
  void loop(uint32_t nowMs) {
    // Expire remote override if Shelly/GATT watchdog timed out
    if (cmd.active && (int32_t)(nowMs - cmd.expiresMs) >= 0) {
      cmd.active = false;
    }

    uint32_t rawReq = 0;
    if (thermRx.popFrame(rawReq)) {
      cache.lastThermFrame = rawReq;
      OpenThermFrame req = otDecode(rawReq);
      if (!req.parityOk) return;

      if (mode == MODE_FAKE_BOILER) {
        // Wait 30 ms (OpenTherm spec: 20..800 ms) then reply to thermostat
        pins.delayUs(30000);
        uint32_t reply = buildFakeBoilerReply(req);
        cache.lastBoilFrame = reply;
        otSendManchester(reply, thermRxIdleHigh, boilerRxInvert,
                         pins.writeThermostatRx, pins.delayUs);
      } else if (mode == MODE_MITM) {
        // Optionally modify CH enable (ID 0) or flow setpoint (ID 1) before sending to boiler
        uint32_t outFrame = rawReq;
        if (cmd.active) {
          if (req.id == OT_ID_STATUS) {
            uint16_t v = req.value & ~(0x0100 | 0x0200);
            if (cmd.chEnable)  v |= 0x0100;
            if (cmd.dhwEnable) v |= 0x0200;
            outFrame = otEncode(req.type, OT_ID_STATUS, v);
          } else if (req.id == OT_ID_TSET && req.type == OT_MSG_WRITE_DATA) {
            outFrame = otEncode(OT_MSG_WRITE_DATA, OT_ID_TSET, otFromFloat(cmd.tSet));
          }
        }
        boilerRx.reset();
        otSendManchester(outFrame, boilerTxIdleHi, thermTxInvert,
                         pins.writeBoilerTx, pins.delayUs);
      }
    }

    uint32_t rawRep = 0;
    if (boilerRx.popFrame(rawRep)) {
      cache.lastBoilFrame = rawRep;
      OpenThermFrame rep = otDecode(rawRep);
      updateCacheFromBoiler(rep);

      if (mode == MODE_MITM && rep.parityOk) {
        // Forward real boiler response back to thermostat display
        otSendManchester(rawRep, thermRxIdleHigh, boilerRxInvert,
                         pins.writeThermostatRx, pins.delayUs);
      }
    }
  }
};
