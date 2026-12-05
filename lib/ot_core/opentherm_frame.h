#pragma once

#include <stdint.h>

// OpenTherm message types (bits 30..28)
static const uint8_t OT_MSG_READ_DATA       = 0;
static const uint8_t OT_MSG_WRITE_DATA      = 1;
static const uint8_t OT_MSG_INVALID_DATA    = 2;
static const uint8_t OT_MSG_READ_ACK        = 4;
static const uint8_t OT_MSG_WRITE_ACK       = 5;
static const uint8_t OT_MSG_DATA_INVALID    = 6;
static const uint8_t OT_MSG_UNKNOWN_DATA_ID = 7;

// Common OpenTherm Data IDs
static const uint8_t OT_ID_STATUS           = 0;   // Master/Slave status flags
static const uint8_t OT_ID_TSET             = 1;   // Control setpoint (flow temp, f8.8)
static const uint8_t OT_ID_MASTER_CONFIG    = 2;
static const uint8_t OT_ID_SLAVE_CONFIG     = 3;
static const uint8_t OT_ID_REMOTE_CMD       = 4;   // Remote command (HB=1 -> boiler lockout reset)
static const uint8_t OT_ID_FAULT_FLAGS      = 5;
static const uint8_t OT_ID_RBP_FLAGS        = 6;   // Remote Boiler Parameter flags
static const uint8_t OT_ID_TSP_COUNT        = 10;  // Number of TSP parameters supported
static const uint8_t OT_ID_FHB_COUNT        = 12;  // Size of Fault History Buffer
static const uint8_t OT_ID_FHB_ENTRY        = 13;  // Fault History Buffer entry
static const uint8_t OT_ID_MAX_REL_MOD      = 14;
static const uint8_t OT_ID_MAX_CAP_MIN_MOD  = 15;  // Max kW (HB) & Min modulation % (LB)
static const uint8_t OT_ID_ROOM_SETPOINT    = 16;
static const uint8_t OT_ID_REL_MOD_LEVEL    = 17;  // Burner modulation % (f8.8)
static const uint8_t OT_ID_CH_PRESSURE      = 18;  // Water pressure bar (f8.8)
static const uint8_t OT_ID_DHW_FLOW         = 19;  // DHW flow rate L/min (f8.8)
static const uint8_t OT_ID_ROOM_TEMP        = 24;
static const uint8_t OT_ID_BOILER_TEMP      = 25;  // Flow temp C (f8.8)
static const uint8_t OT_ID_DHW_TEMP         = 26;  // Hot water temp C (f8.8)
static const uint8_t OT_ID_OUTSIDE_TEMP     = 27;
static const uint8_t OT_ID_RETURN_TEMP      = 28;  // Return temp C (f8.8)
static const uint8_t OT_ID_EXHAUST_TEMP     = 33;  // Exhaust temp C (Immergas: f8.8)
static const uint8_t OT_ID_FAN_SPEED        = 35;  // Boiler fan speed setpoint (HB) & actual (LB) Hz
static const uint8_t OT_ID_FLAME_CURRENT    = 36;  // Electrical current through burner flame (f8.8 uA)
static const uint8_t OT_ID_DHW_BOUNDS       = 48;
static const uint8_t OT_ID_CH_BOUNDS        = 49;
static const uint8_t OT_ID_DHW_SETPOINT     = 56;
static const uint8_t OT_ID_MAX_CH_SETPOINT  = 57;
static const uint8_t OT_ID_MOD_REQ          = 77;  // Immergas: requested burner modulation % (f8.8, tracks ID 17)
static const uint8_t OT_ID_FAN_RPM          = 85;  // Immergas: actual fan speed in RPM (uint16, ~= ID 35 Hz x 60)
static const uint8_t OT_ID_OEM_101          = 101; // Immergas OEM 101 (meaning unknown, always 0 so far)
static const uint8_t OT_ID_OEM_STATE        = 128; // Immergas OEM: burner state (LB)
static const uint8_t OT_ID_OEM_IGNITIONS    = 139; // Immergas OEM: ignition counter (HB)
static const uint8_t OT_ID_OEM_BURNER       = 142; // Immergas OEM: burner-on counter (HB)
static const uint8_t OT_ID_OEM_DIAG         = 115; // OEM diagnostic code (uint16)
static const uint8_t OT_ID_BURNER_STARTS    = 116; // Burner starts counter
static const uint8_t OT_ID_BURNER_HOURS     = 120; // Burner operation hours
static const uint8_t OT_ID_OT_VER_MASTER    = 124;
static const uint8_t OT_ID_OT_VER_SLAVE     = 125;
static const uint8_t OT_ID_MASTER_VER       = 126;
static const uint8_t OT_ID_SLAVE_VER        = 127;

struct OpenThermFrame {
  uint8_t  type;
  uint8_t  id;
  uint16_t value;
  uint32_t raw;
  bool     parityOk;
};

static inline bool otEvenParity(uint32_t v) {
  v ^= v >> 16;
  v ^= v >> 8;
  v ^= v >> 4;
  v ^= v >> 2;
  v ^= v >> 1;
  return (v & 1U) == 0;
}

static inline uint32_t otEncode(uint8_t msgType, uint8_t dataId, uint16_t dataValue) {
  uint32_t frame = ((uint32_t)(msgType & 0x07) << 28)
                 | ((uint32_t)dataId << 16)
                 | (uint32_t)dataValue;
  if (!otEvenParity(frame)) {
    frame |= (1UL << 31);
  }
  return frame;
}

static inline OpenThermFrame otDecode(uint32_t raw) {
  OpenThermFrame f;
  f.raw      = raw;
  f.parityOk = otEvenParity(raw);
  f.type     = (raw >> 28) & 0x07;
  f.id       = (raw >> 16) & 0xFF;
  f.value    = raw & 0xFFFF;
  return f;
}

static inline float otToFloat(uint16_t v) {
  return (int16_t)v / 256.0f;
}

static inline uint16_t otFromFloat(float v) {
  int32_t fixed = (int32_t)(v * 256.0f + (v >= 0 ? 0.5f : -0.5f));
  return (uint16_t)(int16_t)fixed;
}

static inline const char* otMsgTypeName(uint8_t t) {
  switch (t) {
    case OT_MSG_READ_DATA:       return "READ";
    case OT_MSG_WRITE_DATA:      return "WRITE";
    case OT_MSG_INVALID_DATA:    return "INV_DATA";
    case OT_MSG_READ_ACK:        return "READ_ACK";
    case OT_MSG_WRITE_ACK:       return "WRITE_ACK";
    case OT_MSG_DATA_INVALID:    return "DATA_INV";
    case OT_MSG_UNKNOWN_DATA_ID: return "UNK_ID";
    default:                     return "OTHER";
  }
}

static inline const char* otIdName(uint8_t id) {
  switch (id) {
    case OT_ID_STATUS:          return "Status";
    case OT_ID_TSET:            return "TSet";
    case OT_ID_MASTER_CONFIG:   return "MasterCfg";
    case OT_ID_SLAVE_CONFIG:    return "SlaveCfg";
    case OT_ID_REMOTE_CMD:      return "RemCmd";
    case OT_ID_FAULT_FLAGS:     return "Fault";
    case OT_ID_RBP_FLAGS:       return "RBPFlags";
    case OT_ID_TSP_COUNT:       return "TSPCount";
    case OT_ID_FHB_COUNT:       return "FHBCount";
    case OT_ID_FHB_ENTRY:       return "FHBEntry";
    case OT_ID_MAX_REL_MOD:     return "MaxMod";
    case OT_ID_MAX_CAP_MIN_MOD: return "CapMod";
    case OT_ID_ROOM_SETPOINT:   return "RoomSet";
    case OT_ID_REL_MOD_LEVEL:   return "Mod%";
    case OT_ID_CH_PRESSURE:     return "Bar";
    case OT_ID_DHW_FLOW:        return "DhwFlow";
    case OT_ID_ROOM_TEMP:       return "RoomT";
    case OT_ID_BOILER_TEMP:     return "BoilerT";
    case OT_ID_DHW_TEMP:        return "DhwT";
    case OT_ID_OUTSIDE_TEMP:    return "OutT";
    case OT_ID_RETURN_TEMP:     return "ReturnT";
    case OT_ID_EXHAUST_TEMP:    return "ExhaustT";
    case OT_ID_FAN_SPEED:       return "FanSpeed";
    case OT_ID_FLAME_CURRENT:   return "FlameCur";
    case OT_ID_DHW_BOUNDS:      return "DhwBounds";
    case OT_ID_CH_BOUNDS:       return "ChBounds";
    case OT_ID_DHW_SETPOINT:    return "DhwSet";
    case OT_ID_MAX_CH_SETPOINT: return "MaxChSet";
    case OT_ID_MOD_REQ:         return "ModReq%";
    case OT_ID_FAN_RPM:         return "FanRpm";
    case OT_ID_OEM_101:         return "OEM101";
    case OT_ID_OEM_DIAG:        return "OemDiag";
    case OT_ID_BURNER_STARTS:   return "BurnCnt";
    case OT_ID_BURNER_HOURS:    return "BurnHrs";
    case OT_ID_OT_VER_MASTER:   return "OTVerM";
    case OT_ID_OT_VER_SLAVE:    return "OTVerS";
    case OT_ID_MASTER_VER:      return "MasterVer";
    case OT_ID_SLAVE_VER:       return "SlaveVer";
    default:                    return "Custom";
  }
}
