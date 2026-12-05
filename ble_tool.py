#!/usr/bin/env python3
"""
Windows / Cross-platform BLE tool for OpenTherm-MITM (works identically on ESP32 & XIAO nRF52840).
Requires: pip install bleak

Usage:
  python ble_tool.py                                    -> Live dual-packet BTHome v2 reader (0xFCD2)
  python ble_tool.py status                             -> Connect via GATT and read status characteristic
  python ble_tool.py pwr [reset]                        -> Read or reset XIAO nRF52840 runtime power report
  python ble_tool.py set "mode=mitm ch=1 tset=58.5 max_mod=80 wd=15"
                                                        -> Send any key=val settings via GATT
  python ble_tool.py beacon <mode> <ch> <tset> <max_mod> <wd_min>
                                                        -> Broadcast Shelly-compatible BLE Command Beacon (WinRT)
  python ble_tool.py console                            -> Live Bluetooth Serial Console (NUS: logs + commands)
  python ble_tool.py ota [firmware.zip]                 -> Wireless BLE DFU OTA update for XIAO nRF52840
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
TARGET_MAC     = "CE:D1:25:B0:08:8C"
DFU_SVC_UUID   = "00001530-1212-efde-1523-785feabcd123"
DFU_MAC        = "CE:D1:25:B0:08:8D"

MODE_MAP = {"fake": 0, "mirror": 1, "mitm": 2, "keep": 0xFF}


def decode_bthome_v2(data: bytes):
    if not data or (data[0] & 0xE0) != 0x40:
        return None
    out = {"packet_id": None, "temps": [], "mods": [], "counts": []}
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
        elif oid == 0x09 and i < len(data):
            out["counts"].append(data[i]); i += 1
        elif oid == 0x0B and i + 2 < len(data):
            raw = data[i] | (data[i + 1] << 8) | (data[i + 2] << 16)
            out["power_w"] = raw / 100.0; i += 3
        elif oid == 0x0C and i + 1 < len(data):
            out["vdd_v"] = struct.unpack_from("<H", data, i)[0] / 1000.0; i += 2
        elif oid == 0x0F and i < len(data):
            out["ch"] = bool(data[i]); i += 1
        elif oid == 0x10 and i < len(data):
            out["dhw"] = bool(data[i]); i += 1
        elif oid == 0x16 and i < len(data):
            out["mitm_active"] = bool(data[i]); i += 1
        elif oid == 0x1D and i < len(data):
            out["flame"] = bool(data[i]); i += 1
        elif oid == 0x26 and i < len(data):
            out["fault"] = bool(data[i]); i += 1
        elif oid == 0x2E and i < len(data):
            out["mods"].append(data[i]); i += 1
        elif oid == 0x2F and i < len(data):
            out["mod_req"] = data[i]; i += 1
        elif oid == 0x3D and i + 1 < len(data):
            out["counts"].append(struct.unpack_from("<H", data, i)[0]); i += 2
        elif oid == 0x43 and i + 1 < len(data):
            out["current"] = struct.unpack_from("<H", data, i)[0] / 1000.0; i += 2
        else:
            break
    if out["mods"]:
        out["mod"] = out["mods"][0]
        if len(out["mods"]) > 1:
            out["max_mod"] = out["mods"][1]
    if out["counts"]:
        out["fault_code"] = out["counts"][0]
    return out


async def run_bthome_reader():
    print(f"[BLE] Listening for 3-packet BTHome v2 (0xFCD2) from '{TARGET_NAME}' (Ctrl+C to stop)...")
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
            labels = ["BoilerT", "DhwT", "RoomT", "TSet", "RoomSet", "DhwSet"]
            t_str = "  ".join(
                f"{labels[idx] if idx < len(labels) else f'T{idx}'}={val:.2f}C"
                for idx, val in enumerate(parsed["temps"])
            )
            vdd = f"  VDD={parsed['vdd_v']:.3f}V" if "vdd_v" in parsed else ""
            print(
                f"[TEMPS  | {name} {device.address} | {adv.rssi} dBm] pkt={parsed['packet_id']:3d}  {t_str}{vdd}",
                flush=True,
            )
        elif "battery" in parsed:
            print(
                f"[BOILER | {name} {device.address} | {adv.rssi} dBm] pkt={parsed['packet_id']:3d}  "
                f"CH={'ON' if parsed.get('ch') else 'off'}  "
                f"DHW={'ON' if parsed.get('dhw') else 'off'}  "
                f"Flame={'ON' if parsed.get('flame') else 'off'}  "
                f"Fault={'ON' if parsed.get('fault') else 'off'}  "
                f"Mod={parsed.get('mod',0)}%  MaxMod={parsed.get('max_mod',0)}%  "
                f"Power={parsed.get('power_w',0.0):.0f}W  FlameCur={parsed.get('current',0.0):.2f}A  "
                f"Bat={parsed.get('battery',0)}%",
                flush=True,
            )
        elif parsed.get("counts"):
            c = parsed["counts"]
            labels = ["Err", "FHB", "MemberID", "FanSetRPM", "FanRPM", "OEM101"]
            c_str = "  ".join(
                f"{labels[idx] if idx < len(labels) else f'C{idx}'}={val}"
                for idx, val in enumerate(c)
            )
            if "mod_req" in parsed:
                c_str += f"  ModReq={parsed['mod_req']}%"
            print(
                f"[COUNTS | {name} {device.address} | {adv.rssi} dBm] pkt={parsed['packet_id']:3d}  "
                f"MITM={'ON' if parsed.get('mitm_active') else 'off'}  {c_str}",
                flush=True,
            )

    scanner = BleakScanner(detection_callback=on_detect)
    await scanner.start()
    try:
        while True:
            await asyncio.sleep(1.0)
    finally:
        await scanner.stop()


async def find_target(timeout=15.0):
    print(f"[BLE] Scanning for '{TARGET_NAME}' ({TARGET_MAC}) up to {timeout:.0f}s...", flush=True)

    def matches(device, adv):
        name = (device.name or adv.local_name or "")
        return name in (TARGET_NAME, "OT") or device.address.upper() == TARGET_MAC

    dev = await BleakScanner.find_device_by_filter(matches, timeout=timeout)
    if not dev:
        print(f"[BLE] Device '{TARGET_NAME}' not found after {timeout:.0f}s. Make sure it is powered on and advertising.", flush=True)
        sys.exit(1)
    print(f"[BLE] Found {dev.name or TARGET_NAME} ({dev.address})", flush=True)
    return dev


async def find_dfu(timeout=30.0):
    def matches(device, adv):
        name = (device.name or adv.local_name or "")
        return (
            name == "AdaDFU"
            or any("1530" in u.lower() for u in (adv.service_uuids or []))
            or device.address.upper() == DFU_MAC
        )

    return await BleakScanner.find_device_by_filter(matches, timeout=timeout)


async def run_gatt_status():
    dev = await find_target()
    async with BleakClient(dev) as client:
        raw = await client.read_gatt_char(GATT_STAT_UUID)
        print(f"[GATT] Status: {raw.decode('utf-8', errors='replace')}")


async def run_gatt_pwr(reset=False):
    dev = await find_target()
    buf = bytearray()
    got_evt = asyncio.Event()
    reply_line = None

    def on_notify(_sender, data: bytearray):
        nonlocal reply_line
        buf.extend(data)
        while b"\n" in buf:
            raw_l, _, rest = buf.partition(b"\n")
            buf[:] = rest
            txt = raw_l.decode("utf-8", errors="replace").strip()
            if txt.startswith("PWR:"):
                reply_line = txt
                got_evt.set()

    async with BleakClient(dev) as client:
        await client.start_notify(GATT_STAT_UUID, on_notify)
        cmd = "pwr=0" if reset else "pwr=1"
        await client.write_gatt_char(GATT_CMD_UUID, cmd.encode("ascii"), response=True)
        try:
            await asyncio.wait_for(got_evt.wait(), timeout=2.5)
        except asyncio.TimeoutError:
            raw = await client.read_gatt_char(GATT_STAT_UUID)
            txt = raw.decode("utf-8", errors="replace").strip()
            if txt:
                reply_line = txt
        print(f"[GATT] {reply_line or 'No PWR reply received'}")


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


def run_beacon_tx(mode_str, ch_str, tset_str, max_mod_str, wd_str, duration_s=10.5):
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


DFU_CTRL_UUID = "00001531-1212-efde-1523-785feabcd123"
DFU_PKT_UUID  = "00001532-1212-efde-1523-785feabcd123"


async def run_nrf_ble_ota(zip_path: str, retries=1, scan_timeout=15.0, prn=8):
    import json
    import time
    import zipfile
    t_start = time.monotonic()

    with zipfile.ZipFile(zip_path, "r") as zf:
        manifest = json.loads(zf.read("manifest.json").decode("utf-8"))["manifest"]["application"]
        init_pkt = zf.read(manifest["dat_file"])
        fw_bin = zf.read(manifest["bin_file"])
    print(f"[OTA] Loaded {zip_path}: bin={len(fw_bin)} bytes, dat={len(init_pkt)} bytes", flush=True)

    # Step 1: Check if already in AdaDFU bootloader, otherwise trigger DFU from OT-MITM
    dfu_dev = await find_dfu(timeout=4.0)
    if not dfu_dev:
        dev = await find_target(timeout=scan_timeout)
        print(f"[OTA] Triggering BLE DFU mode on {dev.name or TARGET_NAME} ({dev.address})...", flush=True)
        try:
            async with BleakClient(dev) as client:
                await client.start_notify(DFU_CTRL_UUID, lambda _s, _d: None)
                await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x01, 0x04]), response=True)
        except Exception:
            pass  # Expected disconnect when nRF52 reboots into AdaDFU
        await asyncio.sleep(2.0)
        print("[OTA] Scanning for 'AdaDFU' bootloader (up to 30s)...", flush=True)
        dfu_dev = await find_dfu(timeout=30.0)
        if not dfu_dev:
            print("[OTA] Could not find 'AdaDFU' device after reboot.", flush=True)
            sys.exit(1)

    print(f"[OTA] Connecting to bootloader {dfu_dev.name or 'AdaDFU'} ({dfu_dev.address})...", flush=True)
    resp_q = asyncio.Queue()

    def on_ctrl(_sender, data: bytearray):
        resp_q.put_nowait(bytes(data))

    async def wait_resp(expected_op: int, timeout=15.0):
        while True:
            r = await asyncio.wait_for(resp_q.get(), timeout=timeout)
            if len(r) >= 3 and r[0] == 0x10 and r[1] == expected_op:
                if r[2] != 0x01:
                    raise RuntimeError(f"DFU error op=0x{expected_op:02X} status=0x{r[2]:02X}")
                return r

    need_retry = False
    async with BleakClient(dfu_dev) as client:
        await client.start_notify(DFU_CTRL_UUID, on_ctrl)

        # 1) Start DFU Application (op=0x01, type=0x04) + image sizes [SD(4), BL(4), APP(4)]
        await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x01, 0x04]), response=True)
        await client.write_gatt_char(DFU_PKT_UUID, struct.pack("<III", 0, 0, len(fw_bin)), response=False)
        r1 = await asyncio.wait_for(resp_q.get(), timeout=15.0)
        if len(r1) >= 3 and r1[0] == 0x10 and r1[1] == 0x01 and r1[2] == 0x02 and retries > 0:
            print("[OTA] Bootloader in stale state, resetting AdaDFU...", flush=True)
            try:
                await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x06]), response=True)
            except Exception:
                pass
            need_retry = True
        elif not (len(r1) >= 3 and r1[0] == 0x10 and r1[1] == 0x01 and r1[2] == 0x01):
            raise RuntimeError(f"DFU error op=0x01 resp={r1.hex()}")

        if not need_retry:
            # 2) Receive Init Packet (op=0x02, start=0x00 -> data -> end=0x01)
            await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x02, 0x00]), response=True)
            for i in range(0, len(init_pkt), 20):
                await client.write_gatt_char(DFU_PKT_UUID, init_pkt[i:i+20], response=False)
            await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x02, 0x01]), response=True)
            await wait_resp(0x02)

            # 3) Set Packet Receipt Notification every `prn` packets (op=0x08)
            #    Flow control: wait for the nRF52840 0x11 PRN ACK after every `prn` packets so the
            #    SoftDevice RX / flash buffers never overflow. Fewer ACKs = fewer BLE round trips = faster.
            t_upload = time.monotonic()
            await client.write_gatt_char(DFU_CTRL_UUID, struct.pack("<BH", 0x08, prn), response=True)

            # 4) Receive Firmware Image (op=0x03)
            await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x03]), response=True)
            total = len(fw_bin)
            pkt_cnt = 0
            last_pct = -10
            got_done = False
            for i in range(0, total, 20):
                chunk = fw_bin[i:i+20]
                await client.write_gatt_char(DFU_PKT_UUID, chunk, response=False)
                pkt_cnt += 1
                sent = i + len(chunk)
                if pkt_cnt % prn == 0:
                    r = await asyncio.wait_for(resp_q.get(), timeout=10.0)
                    if len(r) >= 3 and r[0] == 0x10:
                        if r[1] == 0x03 and r[2] == 0x01 and sent >= total:
                            got_done = True
                            break
                        raise RuntimeError(f"DFU error during transfer op=0x{r[1]:02X} status=0x{r[2]:02X} at {sent}/{total}")
                    if len(r) >= 5 and r[0] == 0x11:
                        rx_bytes = struct.unpack_from("<I", r, 1)[0]
                        if rx_bytes != sent:
                            raise RuntimeError(f"DFU packet loss: sent={sent} nrf_rx={rx_bytes}")
                    pct = min(100, int(sent * 100 / total))
                    if pct >= last_pct + 10 or pct == 100:
                        last_pct = (pct // 10) * 10
                        print(f"[OTA] Uploading... {pct:3d}% ({sent}/{total} bytes)", flush=True)
            if not got_done:
                await wait_resp(0x03)
            dt = max(0.001, time.monotonic() - t_upload)
            print(f"[OTA] Image received in {dt:.1f}s ({total / 1024 / dt:.2f} KB/s, PRN={prn}). Validating...", flush=True)

            # 5) Validate (op=0x04) & Activate + Reset (op=0x05)
            await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x04]), response=True)
            await wait_resp(0x04)
            print("[OTA] Validated! Activating & rebooting XIAO nRF52840...", flush=True)
            try:
                await client.write_gatt_char(DFU_CTRL_UUID, bytes([0x05]), response=True)
            except Exception:
                pass
            print(f"[OTA] Done in {time.monotonic() - t_start:.1f}s! Device is rebooting with the new firmware.", flush=True)

    if need_retry:
        await asyncio.sleep(3.0)
        await run_nrf_ble_ota(zip_path, retries=retries - 1, scan_timeout=scan_timeout, prn=prn)


async def run_ble_console(duration_s=None, initial_cmd=None):
    dev = await find_target()
    buf = bytearray()

    def on_notify(_sender, data: bytearray):
        buf.extend(data)
        while b"\n" in buf:
            line, _, rest = buf.partition(b"\n")
            buf[:] = rest
            txt = line.decode("utf-8", errors="replace").strip()
            if txt:
                print(f"[BLE-RX] {txt}", flush=True)

    async with BleakClient(dev) as client:
        await client.start_notify(GATT_STAT_UUID, on_notify)
        print("[BLE-CONSOLE] Connected! Type commands (e.g. mode=mirror, mode=fake, scan=1, boiler_t=55) or 'quit'.", flush=True)
        if initial_cmd:
            await client.write_gatt_char(GATT_CMD_UUID, initial_cmd.encode("ascii"), response=True)
            print(f"[BLE-TX] {initial_cmd}", flush=True)

        if duration_s is not None:
            await asyncio.sleep(duration_s)
            return

        loop = asyncio.get_running_loop()
        while True:
            line = await loop.run_in_executor(None, sys.stdin.readline)
            if not line:
                break
            cmd = line.strip()
            if not cmd:
                continue
            if cmd.lower() in ("quit", "exit", "q"):
                break
            await client.write_gatt_char(GATT_CMD_UUID, cmd.encode("ascii"), response=True)
            print(f"[BLE-TX] {cmd}", flush=True)


def main():
    args = sys.argv[1:]
    try:
        if not args:
            asyncio.run(run_bthome_reader())
        elif args[0] == "status":
            asyncio.run(run_gatt_status())
        elif args[0] == "pwr":
            reset = len(args) >= 2 and args[1].lower() in ("reset", "0", "clear")
            asyncio.run(run_gatt_pwr(reset=reset))
        elif args[0] == "set" and len(args) >= 2:
            asyncio.run(run_gatt_set(" ".join(args[1:])))
        elif args[0] == "beacon" and len(args) == 6:
            run_beacon_tx(args[1], args[2], args[3], args[4], args[5])
        elif args[0] == "console":
            dur = None
            init_cmd = None
            i = 1
            while i < len(args):
                if args[i] == "--seconds" and i + 1 < len(args):
                    dur = float(args[i + 1]); i += 2
                elif args[i] == "--send" and i + 1 < len(args):
                    init_cmd = args[i + 1]; i += 2
                else:
                    i += 1
            asyncio.run(run_ble_console(dur, init_cmd))
        elif args[0] == "ota":
            zp = r".pio\build\xiao_nrf52840\firmware.zip"
            scan_to = 15.0
            prn = 8  # Adafruit bootloader max: PRN 9+ fails with 0x06 (8 x 20 B RX buffer)
            i = 1
            while i < len(args):
                if args[i] == "--timeout" and i + 1 < len(args):
                    scan_to = float(args[i + 1]); i += 2
                elif args[i] == "--prn" and i + 1 < len(args):
                    prn = max(1, int(args[i + 1])); i += 2
                else:
                    zp = args[i]; i += 1
            asyncio.run(run_nrf_ble_ota(zp, scan_timeout=scan_to, prn=prn))
        elif args[0] == "cmd" and len(args) == 5:
            asyncio.run(run_gatt_cmd(args[1], args[2], args[3], args[4]))
        else:
            print(__doc__)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
