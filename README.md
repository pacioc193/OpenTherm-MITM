# OpenTherm-MITM

An open-source **OpenTherm man-in-the-middle gateway** that sits between a room thermostat and a gas boiler.
It can emulate the boiler, sniff the bus transparently, or override what the thermostat asks for, and it
publishes the boiler telemetry over **BLE BTHome v2** so it shows up in **Home Assistant** automatically
(directly, or through a Shelly BLU Gateway Gen3).

It runs on an **ESP32** (Wi-Fi + web UI + BLE) or on a **Seeed XIAO nRF52840** (BLE only, ultra-low power,
powered by the thermostat's own 2×AA batteries).

## Tested hardware

| Role | Device |
|---|---|
| Boiler | **Immergas VICTRIX 24 TT ErP** (OpenTherm, MemberID `27`) |
| Thermostat | **EMOS** battery thermostat, receiver board **`2801-OT REV:5`** (terminals `41–44`, no `X40`) |
| Gateway MCU | ESP32-WROOM / ESP32-C3 / ESP32-S3, or Seeed XIAO nRF52840 |
| Home automation | Home Assistant BTHome integration, Shelly BLU Gateway Gen3 |

The gateway is wired **inside the thermostat receiver board**, at logic level (3.3 V), between the thermostat MCU
and the board's OpenTherm line driver/optocoupler. It does **not** connect to the 2-wire OpenTherm bus directly, so
no OpenTherm interface shield is needed. Other boilers and thermostats should work as long as you can find the
MCU-side TX/RX signals of the OpenTherm interface; the Immergas-specific Data IDs below are simply ignored by other
boilers (they answer `UNKNOWN-DATA-ID`).

## Operating modes

| Mode | What it does |
|---|---|
| `fake` (Fake Boiler) | Answers the thermostat as an emulated boiler (IDs `0, 1, 3, 5, 6, 14, 16, 17, 18, 24–28, 48, 49, 56, 57, 124–127`). For bench testing. Default on ESP32. |
| `mirror` | Pure transparent pass-through (edges copied in the ISR) + sniffing. The gateway never transmits on its own. |
| `mitm` | Every thermostat frame is decoded and re-sent to the boiler; replies are routed back. A remote command can override CH/DHW enable, flow setpoint (ID 1), max modulation (ID 14), DHW setpoint (ID 56) and max CH setpoint (ID 57). Default on XIAO nRF52840. |

Remote overrides are protected by a **watchdog** (`wd`, minutes): when it expires the thermostat's own values pass
through again. Setpoints are **clamped** to the ranges the boiler reports (ID 48 / ID 49).

### Child-safety flow cap

On top of the ID 49 range, the CH flow setpoint is limited by a **compile-time hard cap**,
`OT_CH_SAFE_MAX_C` in [`opentherm_mitm.h`](lib/ot_core/opentherm_mitm.h), **65 °C** by default (change it with
`-DOT_CH_SAFE_MAX_C=xx` in `build_flags`). In `mitm` mode no `TSet` (ID 1) or `MaxTSet` (ID 57) write above the cap
reaches the boiler, whoever asks for it: command beacon, BLE GATT, HTTP/serial, or the thermostat itself. It
cannot be raised at runtime.

65 °C is the **absolute** ceiling, meant to be reached only for a few minutes of warm-up at the start of a heating
run. The **normal** ceiling of continuous operation is 55 °C and is enforced by the controller that drives the
gateway (the Shelly heating script and Home Assistant), which knows when a run starts and ramps the setpoint back
down afterwards; the gateway cannot tell warm-up from steady state. Radiators are never hotter than the water
inside them: at 55 °C a burn on bare metal needs about 10 s of contact (EN ISO 13732-1), at 60–65 °C only 1–4 s,
so anything above 55 °C must stay brief (radiators lag the boiler by minutes). The cap does not apply in `mirror`
mode (frames are not modified there) and does not touch domestic hot water. The boiler regulates around the
setpoint, so the real flow can briefly overshoot by a few degrees: set the boiler's own maximum CH temperature
accordingly as a last line of defence.

## Immergas-specific Data IDs

Decoded from live traffic of a VICTRIX 24 TT ErP (correlated with modulation, fan speed and flame state):

| ID | Meaning | Encoding |
|---|---|---|
| `3` | Slave config, LB = MemberID (`27`) | standard |
| `13` | Last entry of the fault history buffer | LB = fault code |
| `35` | Fan speed setpoint (HB) / actual (LB) | Hz — the firmware converts to **RPM (×60)** |
| `36` | Flame (ionisation) current | f8.8, boiler-specific scale |
| `77` | **Requested burner modulation** (leads ID 17 by a few seconds; 51 % at ignition) | f8.8 % |
| `85` | **Actual fan speed** | uint16 **RPM** |
| `101` | Unknown (always 0 so far) | raw |

They are polled in the background (one every 2 s) in `mitm` mode.

## BLE BTHome v2 telemetry (Home Assistant)

Unencrypted BTHome v2 (`UUID 0xFCD2`), 3 packets rotated every second. A packet is only broadcast once all of its
values have been received since boot (or 60 s after the first OpenTherm frame), so Home Assistant never records
boot-time zeros.

| Packet | Objects |
|---|---|
| TEMPS | temperature ×6: flow (25), DHW (26), room (24), flow setpoint (1), room setpoint (16), DHW setpoint (56); voltage: MCU supply |
| BOILER | battery %; power (estimated burner power = 24 kW × modulation); booleans CH, DHW, flame (heat), fault (problem); humidity-% ×2: modulation (17), max modulation (14); current: flame current (36) |
| COUNTS | count ×3: fault code (5), last FHB fault (13), MemberID (3); connectivity: MITM override active; moisture-%: requested modulation (77); count16 ×3: fan setpoint RPM (35), fan actual RPM (85), ID 101 raw |

BTHome has no "RPM" or "modulation" object types, so some values use the closest unit-compatible type
(e.g. modulation as `humidity`/`moisture` %). Rename the entities in Home Assistant as you like.

## Remote control

- **BLE GATT** (both boards): service `6e400001-b5a3-f393-e0a9-e50e24dcca9e`, write `key=val` pairs to
  `…0002`, read/notify status on `…0003`. Example: `mode=mitm ch=1 tset=48.5 max_mod=80 wd=15`.
  Keys: `mode, ch, dhw, tset, max_mod, wd, dhw_set, max_ch, scan, probe, reset_boiler, extra_poll`, plus
  fake-boiler values (`boiler_t, return_t, dhw_t, out_t, mod, bar, flame, fault, fault_code, manual`).
  The legacy 4-byte binary command `[mode, chOn, tSet*2, wd_min]` is still accepted.
- **BLE command beacon** (Shelly `BLE.advertiseOnce()`): manufacturer data `0xFFFF` + `'O','T'` payload, see
  [`ble_cmd_beacon.h`](lib/ot_core/ble_cmd_beacon.h).
- **HTTP** (ESP32 only): `GET /status`, `GET /debug`, `POST /mode?set=fake|mirror|mitm`,
  `GET /ot?ch=1&tset=48.5&wd=300`, `POST /ota`, `POST /ota/github`, `POST /reboot`, live web UI on `/`.

> **Security note:** the HTTP API, the GATT service, the BLE DFU service and the command beacon are
> **unauthenticated**. Anyone in Wi-Fi/BLE range can change the boiler setpoints or flash firmware.
> Use it only on a trusted network and keep the watchdog short.

## Project layout

- `lib/ot_core/` — portable C++ (no ESP32/nRF dependencies)
  - `opentherm_frame.h` — 32-bit frame encode/decode, even parity, f8.8, Data ID names
  - `opentherm_phy.h` — 1 kHz Manchester receiver (edge ISR) and transmitter
  - `opentherm_mitm.h` — modes, boiler cache, bus arbitration, remote override + watchdog, ID scanner, frame log
  - `bthome_v2.h` — BTHome v2 packet builders
  - `ble_gatt_proto.h`, `ble_cmd_beacon.h` — GATT and beacon command protocols
- `src/main_esp32.cpp` — Wi-Fi, web UI, HTTP API, OTA (upload or GitHub release), BLE
- `src/main_nrf.cpp` — XIAO nRF52840: GPIOTE PORT sense, RTC2 clock, PWM0+EasyDMA Manchester TX,
  FreeRTOS tickless sleep, QSPI flash deep power-down, 300 s hardware watchdog, BLE DFU OTA
- `ble_tool.py` — BTHome reader, GATT commands, beacon sender, BLE console, nRF BLE OTA (`pip install bleak`)
- `usb_proxy.py` — local web UI over USB serial or BLE, no Wi-Fi needed (`pip install pyserial`)
- `flash.ps1` / `flash.bat` — build & flash helpers for Windows (x64 and ARM64)

## Build & flash

Requires [PlatformIO](https://platformio.org/) (`pip install platformio`). For ESP32 builds copy
`include/secrets.h.example` to `include/secrets.h` and fill in your Wi-Fi credentials.

```bat
flash.bat esp32 usb          :: build + upload ESP32 over USB
flash.bat esp32 ota          :: build + upload over Wi-Fi to opentherm-mitm.local
flash.bat esp32c3 usb        :: ESP32-C3 (or esp32s3)
flash.bat nrf usb            :: build + upload Seeed XIAO nRF52840 over USB
flash.bat monitor            :: serial monitor (921600 baud)
python ble_tool.py ota       :: wireless BLE DFU update of the XIAO nRF52840 (~2.5 min, PRN 8 = bootloader max)
usb_proxy.bat                :: local web UI at http://localhost:8080
```

On Linux/macOS use `pio run -e esp32dev|esp32c3|esp32s3|xiao_nrf52840 -t upload`.

## Wiring (`include/pins.h`)

| Signal | Direction | ESP32-WROOM | ESP32-C3/S3 | XIAO nRF52840 | Point on EMOS `2801-OT` |
|---|---|---|---|---|---|
| **MCU TX** | thermostat → gateway (`INPUT`) | GPIO 18 | GPIO 4 | D0 | bottom pad of resistor `103` (10 kΩ) |
| **OT TX** | gateway → boiler driver (`OUTPUT`) | GPIO 19 | GPIO 5 | D1 | lifted side of resistor `103` (towards transistor `:L7`) |
| **MCU RX** | gateway → thermostat (`OPEN_DRAIN`) | GPIO 21 | GPIO 6 | D2 | bottom pad of resistor `392` (pull-up stays on the PCB) |
| **OT RX** | boiler optocoupler → gateway (`INPUT_PULLUP`) | GPIO 22 | GPIO 7 | D3 | lifted pin 4 of optocoupler `EL 357N` (Kapton underneath) |
| **GND** | common ground | GND | GND | GND | pin 4 of the RF header on the back (or pad `G`) |
| **VBAT+** | 2×AA supply (*XIAO only*) | — | — | 3V3 | pin 3 of the RF header on the back (**never `BAT+`**) |

Resistor `103` and pin 4 of the `EL 357N` must be lifted so the gateway is physically in series between the
thermostat MCU and the OpenTherm interface. **Remove the batteries before connecting USB-C to the XIAO.**

## License

[MIT](LICENSE)

## Disclaimer

This project interferes with the control of a gas appliance. It is provided as-is, without any warranty.
Modifying your thermostat may void its warranty. The boiler's own safety limits always remain active, but you are
responsible for what you send to it.
