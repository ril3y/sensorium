"""BLE link (bleak). The device exposes a Nordic-UART-style GATT service: the host writes
request frames to RX and receives the response/data byte stream as notifications on TX.
No pairing: scan, connect, subscribe.

bleak is asyncio-based; everything here runs on one private event loop in a background
thread, so the rest of the host (DeviceClient, the MCP server) stays synchronous and it
does not matter whether the caller already has an event loop running.
"""
from __future__ import annotations

import asyncio
import subprocess
import sys
import threading
from concurrent.futures import Future
from dataclasses import dataclass
from typing import Any, Coroutine

from bleak import BleakClient, BleakScanner

SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # host -> device (write)
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # device -> host (notify)
NAME_PREFIX = "sensorium"


_bt_checked = False


def ensure_bluetooth_allowed() -> None:
    """macOS kills (SIGABRT) any process that touches Bluetooth when the app it runs under
    (the terminal, or the app hosting the MCP client) has no Bluetooth usage permission.
    Check first, probing in a child process if needed, so we fail with an explanation
    instead of taking down the caller (e.g. the MCP server)."""
    global _bt_checked
    if _bt_checked or sys.platform != "darwin":
        return
    try:
        from CoreBluetooth import CBManager
        auth = int(CBManager.authorization())   # 0 undetermined, 1 restricted, 2 denied, 3 allowed
    except Exception:
        auth = 0
    if auth in (1, 2):
        raise PermissionError(
            "macOS denies Bluetooth to the app running this process. Allow it in System Settings > "
            "Privacy & Security > Bluetooth (the terminal or MCP host app), then restart it.")
    if auth == 0:
        probe = ("import asyncio\nfrom bleak import BleakScanner\n"
                 "asyncio.run(BleakScanner.discover(timeout=0.5))")
        try:
            r = subprocess.run([sys.executable, "-c", probe], capture_output=True, timeout=90)
        except subprocess.TimeoutExpired:
            raise PermissionError("Bluetooth permission prompt was not answered") from None
        if r.returncode < 0 or r.returncode == 134:
            raise PermissionError(
                "macOS blocked Bluetooth for the app running this process (it has no Bluetooth "
                "usage permission, NSBluetoothAlwaysUsageDescription). Run from an app that has it "
                "(e.g. Terminal.app, which will ask once) or add the key to the host app's Info.plist.")
        if r.returncode != 0:
            raise RuntimeError(f"Bluetooth unavailable: {r.stderr.decode(errors='replace')[-300:]}")
    _bt_checked = True


class _Loop:
    """A single background asyncio loop shared by all BLE work in this process."""

    _lock = threading.Lock()
    _loop: asyncio.AbstractEventLoop | None = None

    @classmethod
    def get(cls) -> asyncio.AbstractEventLoop:
        with cls._lock:
            if cls._loop is None:
                cls._loop = asyncio.new_event_loop()
                threading.Thread(target=cls._loop.run_forever, name="sensorium-ble",
                                 daemon=True).start()
            return cls._loop

    @classmethod
    def run(cls, coro: Coroutine[Any, Any, Any], timeout: float | None = None) -> Any:
        fut: Future = asyncio.run_coroutine_threadsafe(coro, cls.get())
        try:
            return fut.result(timeout)
        except TimeoutError:
            fut.cancel()
            raise


@dataclass
class BleFound:
    address: str     # MAC on Linux/Windows, a CoreBluetooth UUID on macOS
    name: str
    rssi: int | None


def scan(timeout: float = 4.0) -> list[BleFound]:
    """Sensor nodes advertising the service (or the sensorium name), strongest first."""
    async def _scan() -> list[BleFound]:
        found = await BleakScanner.discover(timeout=timeout, return_adv=True)
        out = []
        for dev, adv in found.values():
            name = adv.local_name or dev.name or ""
            uuids = [u.lower() for u in (adv.service_uuids or [])]
            if SERVICE_UUID in uuids or name.startswith(NAME_PREFIX):
                out.append(BleFound(dev.address, name, adv.rssi))
        out.sort(key=lambda f: -(f.rssi or -999))
        return out
    ensure_bluetooth_allowed()
    return _Loop.run(_scan(), timeout + 5)


class BleLink:
    """Connection to one device: write() sends bytes, received notifications are buffered
    for read(). Used by transport.BleTransport."""

    def __init__(self, address: str, connect_timeout: float = 15.0) -> None:
        self.address = address
        self.connect_timeout = connect_timeout
        self._client: BleakClient | None = None
        self._buf = bytearray()
        self._cv = threading.Condition()
        self._connected = False
        self.mtu = 23

    # ---- lifecycle -------------------------------------------------------
    def open(self) -> None:
        ensure_bluetooth_allowed()
        _Loop.run(self._open(), self.connect_timeout + 5)

    async def _open(self) -> None:
        # Accept either an address/UUID or an advertised name ("sensorium-C64A").
        target = self.address
        if target.startswith(NAME_PREFIX):
            # Match the advertised local name too: macOS often has no cached device name.
            dev = await BleakScanner.find_device_by_filter(
                lambda d, adv: target in (adv.local_name, d.name), timeout=self.connect_timeout)
        else:
            dev = await BleakScanner.find_device_by_address(target, timeout=self.connect_timeout)
        if dev is None:
            raise ConnectionError(f"BLE device {target!r} not found (is it advertising and in range?)")
        client = BleakClient(dev, disconnected_callback=self._on_disconnect,
                             timeout=self.connect_timeout)
        await client.connect()
        try:
            await client.start_notify(TX_UUID, self._on_notify)
        except BaseException:
            # Don't leave the device's single connection occupied by a half-open link.
            try:
                await client.disconnect()
            except Exception:
                pass
            raise
        self._client = client
        self._connected = True
        self.mtu = client.mtu_size or 23

    def close(self) -> None:
        if self._client is not None:
            try:
                _Loop.run(self._client.disconnect(), 5)
            except Exception:
                pass
            self._client = None
        self._connected = False
        with self._cv:
            self._cv.notify_all()

    @property
    def is_open(self) -> bool:
        return self._connected

    # ---- data ------------------------------------------------------------
    def _on_notify(self, _char: Any, data: bytearray) -> None:
        with self._cv:
            self._buf += data
            self._cv.notify_all()

    def _on_disconnect(self, _client: BleakClient) -> None:
        self._connected = False
        with self._cv:
            self._cv.notify_all()

    def read(self, timeout: float) -> bytes:
        with self._cv:
            if not self._buf and self._connected:
                self._cv.wait(timeout)
            if not self._buf and not self._connected:
                raise ConnectionError("BLE link lost")
            out = bytes(self._buf)
            self._buf.clear()
            return out

    def write(self, data: bytes) -> None:
        if not self._connected or self._client is None:
            raise ConnectionError("BLE link not connected")
        chunk = max(20, self.mtu - 3)
        parts = [data[i:i + chunk] for i in range(0, len(data), chunk)]
        # Requests normally fit one write: send it without response (one connection interval
        # faster). Multi-part writes use responses to stay flow-controlled.
        response = len(parts) > 1
        for part in parts:
            _Loop.run(self._client.write_gatt_char(RX_UUID, part, response=response), 5)
