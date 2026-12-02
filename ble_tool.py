#!/usr/bin/env python3
"""
Windows / Cross-platform BLE tool for OpenTherm-MITM (works identically on ESP32 & XIAO nRF52840).
Requires: pip install bleak

Usage:
  python ble_tool.py                                    -> Live dual-packet BTHome v2 reader (0xFCD2)
  python ble_tool.py status                             -> Connect via GATT and read status characteristic
  python ble_tool.py set "mode=mitm ch=1 tset=58.5 max_mod=80 wd=15"
                                                        -> Send any key=val settings via GATT
  python ble_tool.py beacon <mode> <ch> <tset> <max_mod> <wd_min>
                                                        -> Broadcast Shelly-compatible BLE Command Beacon (WinRT)
  python ble_tool.py cmd <mode> <ch> <tset> <wd_min>    -> Legacy 4-byte binary GATT command
"""

import asyncio
import struct
import sys

try:
    from bleak import BleakClient, BleakScanner
except ImportError:
    print("Missing bleak. Install it with:  pip install bleak")
    sys.exit(1)

BTHOME_UUID    = "0000fcd2-0000-1000-8000-00805f9b34fb"
GATT_SVC_UUID  = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
GATT_CMD_UUID  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
GATT_STAT_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
TARGET_NAME    = "OT-MITM"

MODE_MAP = {"fake": 0, "mirror": 1, "mitm": 2, "keep": 0xFF}


def decode_bthome_v2(data: bytes):
    if not data or (data[0] & 0xE0) != 0x40:
        return None
    out = {"packet_id": None, "temps": []}
    i = 1
    while i < len(data):
        oid = data[i]
        i += 1
        if oid == 0x00 and i < len(data):
            out["packet_id"] = data[i]; i += 1
        elif oid == 0x01 and i < len(data):
            out["battery"] = data[i]; i += 1
        elif oid == 0x02 and i + 1 < len(data):
            raw = struct.unpack_from("<h", data, i)[0]
            out["temps"].append(raw / 100.0); i += 2
        elif oid == 0x04 and i + 2 < len(data):
            raw = data[i] | (data[i + 1] << 8) | (data[i + 2] << 16)
            out["bar"] = raw / 100000.0; i += 3
        elif oid == 0x0F and i < len(data):
            out["ch"] = bool(data[i]); i += 1
        elif oid == 0x10 and i < len(data):
            out["dhw"] = bool(data[i]); i += 1
        elif oid == 0x1B and i < len(data):
            out["flame"] = bool(data[i]); i += 1
        elif oid == 0x20 and i < len(data):
            out["fault"] = bool(data[i]); i += 1
        elif oid == 0x2E and i < len(data):
            out["mod"] = data[i]; i += 1
        elif oid == 0x3D and i + 1 < len(data):
            out["fault_code"] = struct.unpack_from("<H", data, i)[0]; i += 2
        else:
            break
    return out


async def run_bthome_reader():
    print(f"[BLE] Listening for dual BTHome v2 (0xFCD2) packets from '{TARGET_NAME}' (Ctrl+C to stop)...")
    last_pkt = {}

    def on_detect(device, adv):
        svc = adv.service_data or {}
        payload = svc.get(BTHOME_UUID)
        if not payload:
            return
        parsed = decode_bthome_v2(payload)
        if not parsed:
            return
        if last_pkt.get(device.address) == parsed["packet_id"]:
            return
        last_pkt[device.address] = parsed["packet_id"]
        name = device.name or adv.local_name or TARGET_NAME
        if parsed["temps"]:
            labels = ["BoilerT", "ReturnT", "DhwT", "RoomT", "TSet"]
            t_str = "  ".join(
                f"{labels[idx] if idx < len(labels) else f'T{idx}'}={val:.2f}C"
                for idx, val in enumerate(parsed["temps"])
            )
            print(
                f"[TEMPS  | {name} {device.address} | {adv.rssi} dBm] pkt={parsed['packet_id']:3d}  {t_str}",
                flush=True,
            )
        else:
            print(
                f"[BOILER | {name} {device.address} | {adv.rssi} dBm] pkt={parsed['packet_id']:3d}  "
                f"CH={'ON' if parsed.get('ch') else 'off'}  "
                f"DHW={'ON' if parsed.get('dhw') else 'off'}  "
                f"Flame={'ON' if parsed.get('flame') else 'off'}  "
                f"Fault={'ON' if parsed.get('fault') else 'off'}(E{parsed.get('fault_code',0):03d})  "
                f"Mod={parsed.get('mod',0)}%  Bar={parsed.get('bar',0.0):.2f}  Bat={parsed.get('battery',0)}%",
                flush=True,
            )

    scanner = BleakScanner(detection_callback=on_detect)
    await scanner.start()
    try:
        while True:
            await asyncio.sleep(1.0)
    finally:
        await scanner.stop()


async def find_target():
    print(f"[BLE] Scanning for '{TARGET_NAME}' (or BTHome 0xFCD2)...")

    def matches(device, adv):
        name = (device.name or adv.local_name or "")
        if name == TARGET_NAME:
            return True
        return BTHOME_UUID in (adv.service_data or {})

    dev = await BleakScanner.find_device_by_filter(matches, timeout=8.0)
    if not dev:
        print(f"[BLE] Device '{TARGET_NAME}' not found. Make sure it is powered on and advertising.")
        sys.exit(1)
    print(f"[BLE] Found {dev.name or TARGET_NAME} ({dev.address})")
    return dev


async def run_gatt_status():
    dev = await find_target()
    async with BleakClient(dev) as client:
        raw = await client.read_gatt_char(GATT_STAT_UUID)
        print(f"[GATT] Status: {raw.decode('utf-8', errors='replace')}")


async def run_gatt_set(expr: str):
    dev = await find_target()
    async with BleakClient(dev) as client:
        await client.write_gatt_char(GATT_CMD_UUID, expr.encode("ascii"), response=True)
        print(f"[GATT] Sent SET: {expr}")
        await asyncio.sleep(0.2)
        raw = await client.read_gatt_char(GATT_STAT_UUID)
        print(f"[GATT] Status: {raw.decode('utf-8', errors='replace')}")


async def run_gatt_cmd(mode_str, ch_str, tset_str, wd_str):
    if mode_str not in MODE_MAP:
        print("Invalid mode. Use: fake | mirror | mitm | keep")
        sys.exit(1)
    mode_b = MODE_MAP[mode_str]
    ch_b = 1 if ch_str in ("1", "true", "on") else 0
    tset_x2 = max(0, min(255, int(round(float(tset_str) * 2.0))))
    wd_min = max(0, min(255, int(wd_str)))
    pkt = bytes([mode_b, ch_b, tset_x2, wd_min])

    dev = await find_target()
    async with BleakClient(dev) as client:
        await client.write_gatt_char(GATT_CMD_UUID, pkt, response=True)
        print(f"[GATT] Sent CMD: mode={mode_str} ch={ch_b} tset={tset_x2/2.0:.1f}C wd={wd_min}m (hex={pkt.hex().upper()})")
        await asyncio.sleep(0.2)
        raw = await client.read_gatt_char(GATT_STAT_UUID)
        print(f"[GATT] Status: {raw.decode('utf-8', errors='replace')}")


def run_beacon_tx(mode_str, ch_str, tset_str, max_mod_str, wd_str, duration_s=8.0):
    if mode_str not in MODE_MAP:
        print("Invalid mode. Use: fake | mirror | mitm | keep")
        sys.exit(1)
    try:
        from winrt.windows.devices.bluetooth.advertisement import (
            BluetoothLEManufacturerData,
            BluetoothLEAdvertisementPublisher,
        )
        from winrt.windows.storage.streams import DataWriter
    except ImportError as exc:
        print(f"WinRT BLE publisher unavailable: {exc}")
        sys.exit(1)

    import time
    seq = int(time.time()) % 254 + 1
    mode_b = MODE_MAP[mode_str]
    ch_b = 1 if ch_str in ("1", "true", "on") else 0
    flags = (0x01 if ch_b else 0x00) | 0x02  # chOn | dhwOn
    tset_x2 = max(0, min(255, int(round(float(tset_str) * 2.0))))
    max_mod = max(0, min(100, int(float(max_mod_str))))
    wd_min = max(0, min(255, int(wd_str)))
    dhw_set = 50
    p9 = bytes([ord("O"), ord("T"), seq, mode_b, flags, tset_x2, max_mod, wd_min, dhw_set])
    crc = 0xA5
    for b in p9:
        crc ^= b
    payload = p9 + bytes([crc])

    writer = DataWriter()
    writer.write_bytes(payload)
    mfg = BluetoothLEManufacturerData()
    mfg.company_id = 0xFFFF
    mfg.data = writer.detach_buffer()

    pub = BluetoothLEAdvertisementPublisher()
    pub.advertisement.manufacturer_data.append(mfg)
    pub.start()
    print(
        f"[BEACON] Broadcasting 0xFFFF payload={payload.hex().upper()} "
        f"(seq={seq} mode={mode_str} ch={ch_b} tset={tset_x2/2.0:.1f}C max_mod={max_mod}% wd={wd_min}m) "
        f"for {duration_s:.0f}s...",
        flush=True,
    )
    try:
        time.sleep(duration_s)
    finally:
        pub.stop()
        print("[BEACON] Stopped.", flush=True)


def main():
    args = sys.argv[1:]
    try:
        if not args:
            asyncio.run(run_bthome_reader())
        elif args[0] == "status":
            asyncio.run(run_gatt_status())
        elif args[0] == "set" and len(args) >= 2:
            asyncio.run(run_gatt_set(" ".join(args[1:])))
        elif args[0] == "beacon" and len(args) == 6:
            run_beacon_tx(args[1], args[2], args[3], args[4], args[5])
        elif args[0] == "cmd" and len(args) == 5:
            asyncio.run(run_gatt_cmd(args[1], args[2], args[3], args[4]))
        else:
            print(__doc__)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
