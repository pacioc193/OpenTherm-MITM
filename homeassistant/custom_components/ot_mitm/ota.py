"""Firmware update of the XIAO nRF52840 gateway over Bluetooth.

Legacy Nordic DFU as implemented by the Adafruit bootloader (single bank): START erases the
running application, so from that moment there is no way back except completing a transfer.

Rules that follow from the bootloader sources (0.6.1 .. master):
- START in any state but idle is refused with "invalid state" and erases nothing;
- the count of received bytes survives a disconnection, so a transfer is RESUMED from that byte;
- a system reset (0x06) without a valid application leads to USB recovery on bootloaders older than
  0.10.0: after START it is never sent unless the version is known to be new enough;
- the bootloader keeps the address of the application when that one handed over valid peer data, and
  uses the next address otherwise. The address does not tell who is answering: the DFU revision does.

No Home Assistant imports here: the Bluetooth link, the clock and the storage are passed in.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
import hashlib
import io
import json
from pathlib import Path
import re
import struct
import zipfile

APP_ADDRESS = "CE:D1:25:B0:08:8C"
DFU_ADDRESS = "CE:D1:25:B0:08:8D"
CTRL_UUID = "00001531-1212-efde-1523-785feabcd123"
PKT_UUID = "00001532-1212-efde-1523-785feabcd123"
DFU_REV_UUID = "00001534-1212-efde-1523-785feabcd123"
FW_REV_UUID = "00002a26-0000-1000-8000-00805f9b34fb"

OP_START, OP_INIT, OP_RECEIVE, OP_VALIDATE = 0x01, 0x02, 0x03, 0x04
OP_ACTIVATE, OP_RESET, OP_SIZE, OP_PRN = 0x05, 0x06, 0x07, 0x08
RESPONSE, RECEIPT = 0x10, 0x11
OK, INVALID_STATE = 0x01, 0x02
APP_REVISION, DFU_REVISION = 0x0001, 0x0008  # BLEDfu service in the application, Adafruit bootloader

CHUNK = 20
# Slow on purpose: a dropped packet cannot be recovered on old bootloaders, so the next one leaves only
# after the board confirmed the previous one and had time to write it to flash.
PRN = 1
PAUSE_S = 0.02
MAX_ZIP = 1024 * 1024
MAX_IMAGE = 800 * 1024
SAFE_RESET_VERSION = (0, 10, 0)

NO_PROGRESS_S = 900.0  # give up after this long without a single new byte
GONE_S = 180.0  # erased and silent for this long: needs the USB cable

IDLE, DRY_RUN, TRANSFER, RESUME = "fermo", "prova", "trasferimento", "ripresa"
VERIFY, DONE, FAILED, CABLE = "verifica", "riuscito", "fallito", "serve_cavo"


class OtaError(Exception):
    """Stop with state "fallito"."""


class NeedsCable(OtaError):
    """Stop with state "serve_cavo"."""


class LinkLost(Exception):
    """Connection dropped or silent: reconnect and resume."""


class AppRunning(Exception):
    """The application answers instead of the bootloader."""


class Corrupt(Exception):
    """The image in flash is not the one sent."""


@dataclass(frozen=True)
class Image:
    sha256: str
    init: bytes
    firmware: bytes


def crc16(data: bytes) -> int:
    """CRC used by the bootloader (CCITT, initial value 0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc = ((crc >> 8) | (crc << 8)) & 0xFFFF
        crc ^= byte
        crc ^= (crc & 0xFF) >> 4
        crc = (crc ^ (crc << 12)) & 0xFFFF
        crc = (crc ^ ((crc & 0xFF) << 5)) & 0xFFFF
    return crc


def load_image(folder: Path, name: str, sha256: str) -> Image:
    """Read and check the package. Blocking: run it in the executor."""
    sha256 = sha256.lower()
    if not re.fullmatch(r"[0-9a-f]{64}", sha256):
        raise OtaError("sha256 non valido")
    if name != f"{sha256}.zip":
        raise OtaError("il nome del file deve essere lo SHA-256 seguito da .zip")
    path = folder / name
    if path.is_symlink() or not path.is_file():
        raise OtaError(f"file non trovato: {name}")
    with path.open("rb") as handle:
        raw = handle.read(MAX_ZIP + 1)
    if len(raw) > MAX_ZIP:
        raise OtaError("file troppo grande")
    if hashlib.sha256(raw).hexdigest() != sha256:
        raise OtaError("lo SHA-256 del file non torna")

    try:
        with zipfile.ZipFile(io.BytesIO(raw)) as package:
            sizes = {info.filename: info.file_size for info in package.infolist()}
            if len(sizes) != 3 or len(package.infolist()) != 3 or sizes.get("manifest.json", MAX_ZIP) > 4096:
                raise OtaError("contenuto dello zip inatteso")
            manifest = json.loads(package.read("manifest.json"))["manifest"]
            if set(manifest) - {"dfu_version"} != {"application"}:
                raise OtaError("non è un aggiornamento della sola applicazione")
            bin_name = manifest["application"]["bin_file"]
            dat_name = manifest["application"]["dat_file"]
            if set(sizes) != {"manifest.json", bin_name, dat_name}:
                raise OtaError("contenuto dello zip inatteso")
            if not bin_name.endswith(".bin") or not dat_name.endswith(".dat"):
                raise OtaError("contenuto dello zip inatteso")
            if sizes[bin_name] > MAX_IMAGE or sizes[dat_name] > 64:
                raise OtaError("immagine troppo grande")
            firmware, init = package.read(bin_name), package.read(dat_name)
    except (zipfile.BadZipFile, KeyError, TypeError, ValueError) as err:
        raise OtaError(f"zip non leggibile: {err}") from err

    if not firmware or len(firmware) % 4:
        raise OtaError("dimensione dell'immagine non valida")
    # Same check the bootloader does at the end, when the old application is already gone.
    if len(init) < 12 or struct.unpack_from("<H", init)[0] != 0x0052:
        raise OtaError("il file .dat non è per questo chip")
    if struct.unpack_from("<H", init, len(init) - 2)[0] != crc16(firmware):
        raise OtaError("il CRC dell'immagine non torna")
    return Image(sha256, init, firmware)


def parse_version(text: str | None) -> tuple[int, int, int] | None:
    found = re.search(r"(\d+)\.(\d+)\.(\d+)", text or "")
    return tuple(int(part) for part in found.groups()) if found else None


class DfuSession:
    """One connection to the board."""

    def __init__(self, client, replies: asyncio.Queue, info=None) -> None:
        self.client = client
        self.replies = replies
        self.info = info
        self.is_app = False

    async def identify(self) -> bool:
        """Ask who is answering. False if it cannot be told: then nothing must be written."""
        try:
            async with asyncio.timeout(10):
                raw = bytes(await self.client.read_gatt_char(DFU_REV_UUID))
        except Exception:  # noqa: BLE001 - every backend error means the same here
            return False
        revision = int.from_bytes(raw, "little") if len(raw) == 2 else None
        self.is_app = revision == APP_REVISION
        return revision in (APP_REVISION, DFU_REVISION)

    async def ctrl(self, *data: int) -> None:
        await self._write(CTRL_UUID, bytes(data), True)

    async def packet(self, data: bytes) -> None:
        await self._write(PKT_UUID, data, False)

    async def _write(self, uuid: str, data: bytes, response: bool) -> None:
        try:
            async with asyncio.timeout(15):
                await self.client.write_gatt_char(uuid, data, response=response)
        except Exception as err:  # noqa: BLE001 - every backend error means the same here
            raise LinkLost(str(err) or type(err).__name__) from err

    async def next(self, timeout: float) -> bytes:
        try:
            async with asyncio.timeout(timeout):
                reply = await self.replies.get()
        except TimeoutError as err:
            raise LinkLost("nessuna risposta") from err
        if reply is None:
            raise LinkLost("collegamento caduto")
        return reply

    async def response(self, op: int, timeout: float = 15) -> bytes:
        """Wait for the response to `op`, skipping older ones."""
        while True:
            reply = await self.next(timeout)
            if len(reply) >= 3 and reply[0] == RESPONSE and reply[1] == op:
                return reply

    async def received(self) -> int:
        await self.ctrl(OP_SIZE)
        reply = await self.response(OP_SIZE)
        if len(reply) < 7:
            raise LinkLost("conteggio non leggibile")
        return struct.unpack_from("<I", reply, 3)[0]

    async def version(self) -> str | None:
        try:
            async with asyncio.timeout(10):
                raw = await self.client.read_gatt_char(FW_REV_UUID)
        except Exception:  # noqa: BLE001 - optional information
            return None
        return bytes(raw).decode("utf-8", "replace").strip("\x00 ") or None


class Updater:
    """Runs one dry run or one update.

    link:    seen(address, since, timeout) -> object with .rssi/.source, or None
             connect(address) -> (client, replies queue); None is queued when the link drops
             now() -> monotonic seconds
    session: load() -> sha256 of a transfer left open, save(sha256), clear()
    report:  report(state, **attributes)
    """

    def __init__(self, link, session, report: Callable[..., None]) -> None:
        self.link = link
        self.session = session
        self.report = report
        self.version: tuple[int, int, int] | None = None
        self.erased = False
        self.activated = False
        self.activated_at = 0.0
        self.board: DfuSession | None = None
        self.link_error: str | None = None
        self.owned = False
        self.attempts = 0
        self.best = 0
        self.progress_at = 0.0
        self.alive_at = 0.0

    async def run(self, image: Image, dry_run: bool) -> None:
        self.report(
            DRY_RUN if dry_run else TRANSFER,
            prova=dry_run, sha256=image.sha256, totale=len(image.firmware),
            byte=0, percentuale=0, tentativi=0, bootloader=None, errore=None,
        )
        try:
            await self._run(image, dry_run)
        finally:
            await self._close()

    async def _run(self, image: Image, dry_run: bool) -> None:
        pending = await self.session.load()
        if not await self._find(self.link.now() - 15, 25):
            if pending:
                raise OtaError("aggiornamento rimasto a metà e scheda non raggiungibile")
            raise OtaError(self._why("scheda non raggiungibile via Bluetooth"))
        if self.board.is_app:
            if pending:  # the application is running: nothing is pending any more
                await self._pending(None)
                pending = None
            await self._enter_dfu()
            self.owned = True
        if pending and dry_run:
            raise OtaError("aggiornamento rimasto a metà: va ripreso, non provato")
        if pending and pending != image.sha256:
            raise OtaError(f"aggiornamento rimasto a metà con un altro file: riprendere {pending}")
        self.erased = bool(pending)
        self.report(None, segnale=self.board.info.rssi, adattatore=self.board.info.source)
        if dry_run:
            await self._dry_run()
        else:
            await self._update(image)

    async def _pending(self, sha256: str | None) -> None:
        """Remember the transfer left open and publish it before any state that depends on it."""
        if sha256 is None:
            await self.session.clear()
        else:
            await self.session.save(sha256)
        self.report(None, da_riprendere=sha256)

    def _why(self, text: str) -> str:
        return f"{text} ({self.link_error})" if self.link_error else text

    async def _find(self, since: float, timeout: float) -> bool:
        """Connect to the board, whichever address it uses, and learn who is answering.

        Only advertisements newer than `since` count. The connection is left in self.board.
        """
        await self._close()
        self.link_error = None
        end = self.link.now() + timeout
        while True:
            for address in (DFU_ADDRESS, APP_ADDRESS):
                info = await self.link.seen(address, since, 0)
                if info is None:
                    continue
                try:
                    client, replies = await self.link.connect(address)
                except Exception as err:  # noqa: BLE001
                    self.link_error = str(err) or type(err).__name__
                    continue
                self.board = DfuSession(client, replies, info)
                if await self.board.identify():
                    return True
                self.link_error = "la scheda non dice se è in modalità aggiornamento"
                await self._close()
            if self.link.now() >= end:
                return False
            await asyncio.sleep(0.25)

    async def _enter_dfu(self) -> None:
        """Ask the application to restart in the bootloader and connect to it."""
        refused = None
        asked = self.link.now()
        try:
            async with asyncio.timeout(15):
                await self.board.client.write_gatt_char(CTRL_UUID, bytes([OP_START, 0x04]), response=True)
        except Exception as err:  # noqa: BLE001 - normal when the board restarts while answering
            refused = str(err) or type(err).__name__
        if not await self._find(asked, 60):
            raise OtaError(self._why(
                "la scheda non risponde dopo la richiesta di aggiornamento: firmware vecchio intatto, "
                "togliere e rimettere le pile"
            ))
        if self.board.is_app:
            raise OtaError(
                "la scheda non è entrata in modalità aggiornamento" + (f" ({refused})" if refused else "")
            )

    async def _open(self) -> DfuSession:
        """Return the open connection to the bootloader, or make a new one."""
        if self.board is None and not await self._find(self.link.now() - 5, 20):
            raise LinkLost(self._why("collegamento non riuscito"))
        if self.board.is_app:
            raise AppRunning
        self.alive_at = self.link.now()
        text = await self.board.version()
        if text:
            self.version = parse_version(text) or self.version
            self.report(None, bootloader=text)
        return self.board

    async def _close(self) -> None:
        board, self.board = self.board, None
        if board is None:
            return
        try:
            async with asyncio.timeout(10):
                await board.client.disconnect()
        except Exception:  # noqa: BLE001
            pass

    async def _dry_run(self) -> None:
        """Enter the bootloader, read its version, restart the untouched application."""
        if not self.owned:
            raise OtaError("la scheda era già in modalità aggiornamento: prova non eseguita")
        for attempt in range(1, 11):
            self.report(None, tentativi=attempt)
            try:
                board = await self._open()
                if await board.received():
                    raise OtaError("la scheda ha un trasferimento a metà: prova non eseguita")
                asked = self.link.now()
                try:
                    await board.ctrl(OP_RESET)  # no START was sent: the application is intact
                except LinkLost:
                    pass  # it may restart before answering
                await self._find(asked, 45)  # the next round reads who is answering now
            except AppRunning:
                self.report(DONE, errore=None)
                return
            except LinkLost as err:
                self.report(None, errore=str(err))
                await self._close()
        raise OtaError(
            "la scheda non è ripartita dopo la prova: firmware vecchio intatto, togliere e rimettere le pile"
        )

    def _done(self, image: Image) -> None:
        self.report(DONE, percentuale=100, byte=len(image.firmware), errore=None)

    async def _update(self, image: Image) -> None:
        self.progress_at = self.alive_at = self.link.now()
        restarts = 0
        while True:
            self.attempts += 1
            self.report(None, tentativi=self.attempts)
            try:
                await self._transfer(await self._open(), image)
            except AppRunning:
                await self._pending(None)
                if self.activated:
                    self._done(image)
                    return
                raise OtaError("la scheda è ripartita da sola prima della fine: controllare e riprovare") from None
            except LinkLost as err:
                self.report(RESUME if self.erased else TRANSFER, errore=str(err))
            except Corrupt as err:
                if self.version is None or self.version < SAFE_RESET_VERSION or restarts >= 2:
                    raise NeedsCable(f"immagine rovinata nel trasferimento: {err}") from err
                restarts += 1
                self.best = 0
                self.progress_at = self.link.now()
                self.report(RESUME, errore=str(err), byte=0, percentuale=0)
                try:
                    await self.board.ctrl(OP_RESET)
                except LinkLost:
                    pass
            await self._close()

            if self.activated:
                self.report(VERIFY)
                if await self._find(self.activated_at, 120):
                    if self.board.is_app:
                        await self._pending(None)
                        self._done(image)
                        return
                    self.activated = False  # not restarted: look at the bootloader again
            now = self.link.now()
            if self.erased and now - self.alive_at > GONE_S:
                if self.board is None and not await self._find(now - 30, 5):
                    raise NeedsCable("la scheda non risponde più dopo la cancellazione")
                self.alive_at = now
            if not self.erased and now - self.progress_at > GONE_S:
                raise OtaError(
                    "non riesco a iniziare il trasferimento: firmware vecchio intatto, togliere e rimettere le pile"
                )
            if now - self.progress_at > NO_PROGRESS_S:
                raise OtaError("nessun progresso: riprendere subito con lo stesso file")
            await asyncio.sleep(1)

    async def _transfer(self, session: DfuSession, image: Image) -> None:
        total = len(image.firmware)
        done = await session.received()
        if done > total or (done % CHUNK and done != total):
            raise Corrupt(f"conteggio inatteso: {done}")
        if done and not self.erased:
            raise OtaError("la scheda ha un trasferimento a metà iniziato da altri")
        if done == 0:
            await self._begin(session, image)
        self._progress(done, total)
        if done < total:
            await session.ctrl(OP_PRN, *struct.pack("<H", PRN))
            await session.ctrl(OP_RECEIVE)
            self.report(TRANSFER, errore=None)
            await self._send(session, image.firmware, done)

        self.report(VERIFY)
        await session.ctrl(OP_VALIDATE)
        status = (await session.response(OP_VALIDATE, 30))[2]
        if status not in (OK, INVALID_STATE):  # invalid state: validated before the link dropped
            raise Corrupt(f"controllo finale non superato ({status})")
        self.activated, self.activated_at = True, self.link.now()
        try:
            await session.ctrl(OP_ACTIVATE)
        except LinkLost:
            pass  # it restarts while answering

    async def _begin(self, session: DfuSession, image: Image) -> None:
        resumed = self.erased
        await self._pending(image.sha256)  # before START, so a restart of HA can resume
        self.erased = True
        await session.ctrl(OP_START, 0x04)
        await session.packet(struct.pack("<III", 0, 0, len(image.firmware)))
        status = (await session.response(OP_START, 30))[2]
        foreign = status == INVALID_STATE and not (resumed or self.owned)
        if foreign or status not in (OK, INVALID_STATE):  # refused: this START erased nothing
            if not resumed:  # an earlier one may have: then the transfer stays open
                await self._pending(None)
                self.erased = False
            if foreign:
                raise OtaError("la scheda ha un trasferimento iniziato da altri")
            raise OtaError(f"la scheda ha rifiutato l'inizio ({status})")
        for _ in range(3):
            await session.ctrl(OP_INIT, 0x00)
            for i in range(0, len(image.init), CHUNK):
                await session.packet(image.init[i : i + CHUNK])
            await session.ctrl(OP_INIT, 0x01)
            result = (await session.response(OP_INIT))[2]
            # Invalid state after a refused START means the init packet was already accepted.
            if result == OK or (result == INVALID_STATE and status == INVALID_STATE):
                break
        else:
            raise OtaError("la scheda ha rifiutato la descrizione del firmware")
        if await session.received():  # also drains late replies to the init packet
            raise Corrupt("byte inattesi prima dell'invio")
        self.best = 0  # newer bootloaders restart after 6 silent minutes and count from zero again

    async def _send(self, session: DfuSession, firmware: bytes, start: int) -> None:
        total = len(firmware)
        packets = 0
        for offset in range(start, total, CHUNK):
            chunk = firmware[offset : offset + CHUNK]
            await session.packet(chunk)
            packets += 1
            sent = offset + len(chunk)
            if packets % PRN or sent == total:
                continue
            reply = await session.next(15)
            if reply[0] == RESPONSE:
                raise Corrupt(f"errore della scheda a {sent} byte: {reply.hex()}")
            if reply[0] != RECEIPT or len(reply) < 5 or struct.unpack_from("<I", reply, 1)[0] != sent:
                raise Corrupt(f"pacchetti persi a {sent} byte: {reply.hex()}")
            self._progress(sent, total)
            await asyncio.sleep(PAUSE_S)
        reply = await session.response(OP_RECEIVE, 30)
        if reply[2] != OK:
            raise Corrupt(f"errore della scheda alla fine: {reply.hex()}")
        self._progress(total, total)

    def _progress(self, done: int, total: int) -> None:
        self.alive_at = self.link.now()
        if done <= self.best:
            return
        step = done * 20 // total > self.best * 20 // total
        self.best = done
        self.progress_at = self.alive_at
        if step or done == total:
            self.report(None, byte=done, percentuale=done * 100 // total)
