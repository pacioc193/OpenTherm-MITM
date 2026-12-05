"""OpenTherm MITM gateway: send GATT commands from Home Assistant.

Secondary command path next to the Shelly beacon. Uses Home Assistant's own
Bluetooth stack (any connectable adapter, e.g. a USB dongle). The link is opened
only for the command and closed right after, so the gateway's battery is not
drained; the gateway keeps advertising BTHome while connected (2 peripheral
links), so its sensors do not freeze.

Note: the Shelly command beacon re-applies mode, CH on/off, flow setpoint,
max modulation and DHW setpoint on every burst; a direct command for those
values only lasts until the next beacon. Diagnostics (probe, write, scan,
reset_boiler, dbg, pwr) are not touched by the beacon.
"""

from __future__ import annotations

import asyncio
import logging

import voluptuous as vol
from bleak_retry_connector import BleakClientWithServiceCache, establish_connection

from homeassistant.components import bluetooth
from homeassistant.core import HomeAssistant, ServiceCall, ServiceResponse, SupportsResponse
from homeassistant.exceptions import HomeAssistantError
import homeassistant.helpers.config_validation as cv
from homeassistant.helpers.typing import ConfigType

_LOGGER = logging.getLogger(__name__)

DOMAIN = "ot_mitm"
CMD_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
STAT_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
DEFAULT_ADDRESS = "CE:D1:25:B0:08:8C"
MAX_LINES = 40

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


async def async_setup(hass: HomeAssistant, config: ConfigType) -> bool:
    conf = config.get(DOMAIN) or {}
    default_address = conf.get("address", DEFAULT_ADDRESS).upper()
    lock = asyncio.Lock()  # one GATT session at a time

    async def send(call: ServiceCall) -> ServiceResponse:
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
                status = bytes(await client.read_gatt_char(STAT_UUID)).decode("utf-8", "replace").strip()
            except Exception as err:  # noqa: BLE001
                raise HomeAssistantError(f"Command '{command}' failed: {err}") from err
            finally:
                await client.disconnect()  # link only for the command: no idle battery drain

        _LOGGER.info("ot_mitm %s -> %s", command, status)
        hass.bus.async_fire(f"{DOMAIN}_reply", {"command": command, "status": status, "lines": lines})
        return {"command": command, "status": status, "lines": lines}

    hass.services.async_register(
        DOMAIN, "send", send, schema=SEND_SCHEMA, supports_response=SupportsResponse.OPTIONAL
    )
    return True
