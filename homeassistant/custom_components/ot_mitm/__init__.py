"""OpenTherm MITM gateway: send GATT commands and update the firmware from Home Assistant.

Secondary command path next to the Shelly beacon. Uses Home Assistant's own
Bluetooth stack (any connectable adapter, e.g. a USB dongle). The link is opened
only for the command and closed right after, so the gateway's battery is not
drained; the gateway keeps advertising BTHome while connected (2 peripheral
links), so its sensors do not freeze.

Note: the Shelly command beacon re-applies mode, CH on/off, flow setpoint,
max modulation and DHW setpoint on every burst; a direct command for those
values only lasts until the next beacon. Diagnostics (probe, write, scan,
reset_boiler, dbg, pwr) are not touched by the beacon.

ot_mitm.ota replies at once and works in the background: progress is in
sensor.ot_mitm_ota. The update procedure and its safety rules are in ota.py.
"""

from __future__ import annotations

import asyncio
import logging
from pathlib import Path
import time

import voluptuous as vol
from bleak_retry_connector import BleakClientWithServiceCache, establish_connection

from homeassistant.components import bluetooth
from homeassistant.core import HomeAssistant, ServiceCall, ServiceResponse, SupportsResponse
from homeassistant.exceptions import HomeAssistantError
import homeassistant.helpers.config_validation as cv
from homeassistant.helpers.storage import Store
from homeassistant.helpers.typing import ConfigType
from homeassistant.util import dt as dt_util

from . import ota

_LOGGER = logging.getLogger(__name__)

DOMAIN = "ot_mitm"
CMD_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
STAT_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
DEFAULT_ADDRESS = ota.APP_ADDRESS
MAX_LINES = 40
OTA_ENTITY = "sensor.ot_mitm_ota"
OTA_FOLDER = "ot_mitm_firmware"

CONFIG_SCHEMA = vol.Schema(
    {DOMAIN: vol.Schema({vol.Optional("address", default=DEFAULT_ADDRESS): cv.string})},
    extra=vol.ALLOW_EXTRA,
)

SEND_SCHEMA = vol.Schema(
    {
        vol.Required("command"): vol.All(cv.string, vol.Length(min=1, max=64)),
        vol.Optional("address"): cv.string,
        vol.Optional("wait", default=1.5): vol.All(vol.Coerce(float), vol.Range(min=0, max=30)),
    }
)

OTA_SCHEMA = vol.Schema(
    {
        vol.Required("file"): cv.string,
        vol.Required("sha256"): cv.string,
        vol.Optional("prova", default=True): cv.boolean,
    }
)


class HaLink:
    """Bluetooth access for the updater, through Home Assistant's connectable adapters."""

    def __init__(self, hass: HomeAssistant) -> None:
        self._hass = hass
        self._devices: dict = {}

    @staticmethod
    def now() -> float:
        return time.monotonic()

    async def seen(self, address: str, since: float, timeout: float):
        """Return the last advertisement if newer than `since`, waiting up to `timeout`."""
        end = self.now() + timeout
        while True:
            info = bluetooth.async_last_service_info(self._hass, address, connectable=True)
            if info is not None and info.time >= since:
                self._devices[address] = info.device
                return info
            if self.now() >= end:
                return None
            await asyncio.sleep(0.25)

    async def connect(self, address: str):
        """Connect and subscribe to the DFU control point."""
        device = (
            bluetooth.async_ble_device_from_address(self._hass, address, connectable=True)
            or self._devices.get(address)
        )
        if device is None:
            raise HomeAssistantError(f"{address} non raggiungibile")
        replies: asyncio.Queue = asyncio.Queue()
        client = await establish_connection(
            BleakClientWithServiceCache,
            device,
            f"OT-MITM {address}",
            disconnected_callback=lambda _client: replies.put_nowait(None),
            max_attempts=2,
            use_services_cache=False,  # application and bootloader may share the address
        )
        try:
            if client.services.get_characteristic(ota.CTRL_UUID) is None:
                await client.clear_cache()
                raise HomeAssistantError("servizio di aggiornamento non trovato")
            async with asyncio.timeout(15):
                await client.start_notify(
                    ota.CTRL_UUID, lambda _char, data: replies.put_nowait(bytes(data))
                )
        except BaseException:
            await client.disconnect()
            raise
        return client, replies


class HaSession:
    """Remembers a transfer left open, also across a restart of Home Assistant."""

    def __init__(self, hass: HomeAssistant) -> None:
        self._store: Store = Store(hass, 1, f"{DOMAIN}_ota")

    async def load(self) -> str | None:
        return ((await self._store.async_load()) or {}).get("sha256")

    async def save(self, sha256: str) -> None:
        await self._store.async_save({"sha256": sha256})

    async def clear(self) -> None:
        await self._store.async_save({"sha256": None})


async def async_setup(hass: HomeAssistant, config: ConfigType) -> bool:
    conf = config.get(DOMAIN) or {}
    default_address = conf.get("address", DEFAULT_ADDRESS).upper()
    lock = asyncio.Lock()  # one GATT session at a time
    session = HaSession(hass)
    status = {"state": ota.IDLE, "attributes": {"friendly_name": "Gateway: aggiornamento firmware"}}
    running = False

    def report(state: str | None, **attributes) -> None:
        if state is not None:
            status["state"] = state
        status["attributes"].update(attributes)
        hass.states.async_set(OTA_ENTITY, status["state"], dict(status["attributes"]))

    async def send(call: ServiceCall) -> ServiceResponse:
        if running:
            raise HomeAssistantError("Firmware update in progress")
        address = call.data.get("address", default_address).upper()
        command = call.data["command"].strip()
        device = bluetooth.async_ble_device_from_address(hass, address, connectable=True)
        if device is None:
            raise HomeAssistantError(f"{address} is not in range of a connectable Bluetooth adapter")

        lines: list[str] = []

        def on_notify(_char, data: bytearray) -> None:
            if len(lines) < MAX_LINES:
                lines.append(bytes(data).decode("utf-8", "replace").strip())

        async with lock:
            if running:
                raise HomeAssistantError("Firmware update in progress")
            try:
                client = await establish_connection(
                    BleakClientWithServiceCache, device, "OT-MITM", max_attempts=3
                )
            except Exception as err:  # noqa: BLE001 - surfaced to the caller
                raise HomeAssistantError(f"Cannot connect to {address}: {err}") from err
            try:
                try:
                    await client.start_notify(STAT_UUID, on_notify)
                except Exception:  # noqa: BLE001 - notifications are optional
                    _LOGGER.debug("Status notifications not available")
                await client.write_gatt_char(CMD_UUID, command.encode(), response=True)
                await asyncio.sleep(call.data["wait"])
                status_line = bytes(await client.read_gatt_char(STAT_UUID)).decode("utf-8", "replace").strip()
            except Exception as err:  # noqa: BLE001
                raise HomeAssistantError(f"Command '{command}' failed: {err}") from err
            finally:
                await client.disconnect()  # link only for the command: no idle battery drain

        _LOGGER.info("ot_mitm %s -> %s", command, status_line)
        hass.bus.async_fire(f"{DOMAIN}_reply", {"command": command, "status": status_line, "lines": lines})
        return {"command": command, "status": status_line, "lines": lines}

    async def run_ota(image: ota.Image, dry_run: bool) -> None:
        nonlocal running
        try:
            async with lock:
                await ota.Updater(HaLink(hass), session, report).run(image, dry_run)
        except ota.NeedsCable as err:
            _LOGGER.error("Firmware update needs the USB cable: %s", err)
            report(ota.CABLE, errore=str(err))
        except ota.OtaError as err:
            _LOGGER.error("Firmware update stopped: %s", err)
            report(ota.FAILED, errore=str(err))
        except Exception as err:  # noqa: BLE001 - always leave a readable state
            _LOGGER.exception("Firmware update failed")
            report(ota.FAILED, errore=f"{type(err).__name__}: {err}")
        finally:
            try:
                report(None, da_riprendere=await session.load())
            except Exception:  # noqa: BLE001 - the updater already published it
                _LOGGER.exception("Pending firmware update not readable")
            running = False
            report(None, fine=dt_util.now().isoformat(timespec="seconds"))

    async def start_ota(call: ServiceCall) -> ServiceResponse:
        nonlocal running
        if running:
            raise HomeAssistantError("Aggiornamento già in corso")
        running = True
        try:
            image = await hass.async_add_executor_job(
                ota.load_image, Path(hass.config.path(OTA_FOLDER)), call.data["file"], call.data["sha256"]
            )
        except BaseException as err:
            running = False
            if isinstance(err, ota.OtaError):
                raise HomeAssistantError(f"Aggiornamento non avviato: {err}") from err
            raise
        dry_run = call.data["prova"]
        report(None, inizio=dt_util.now().isoformat(timespec="seconds"), fine=None)
        hass.async_create_background_task(run_ota(image, dry_run), f"{DOMAIN} firmware update")
        return {"avviato": True, "prova": dry_run, "sha256": image.sha256, "byte": len(image.firmware)}

    hass.services.async_register(
        DOMAIN, "send", send, schema=SEND_SCHEMA, supports_response=SupportsResponse.OPTIONAL
    )
    hass.services.async_register(
        DOMAIN, "ota", start_ota, schema=OTA_SCHEMA, supports_response=SupportsResponse.OPTIONAL
    )
    pending = await session.load()
    if pending:
        report(ota.FAILED, sha256=pending, da_riprendere=pending, errore="aggiornamento rimasto a metà: riprendere con lo stesso file")
    else:
        report(ota.IDLE, da_riprendere=None)
    return True
