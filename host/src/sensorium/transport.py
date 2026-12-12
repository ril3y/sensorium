"""Byte-stream links to a device: USB serial and BLE today. The client only sees Transport,
so a new link (e.g. Wi-Fi) needs no change to the protocol or MCP layers."""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import serial
from serial.tools import list_ports

ESPRESSIF_VID = 0x303A
DEFAULT_BAUD = 750000   # 921600 does not work through the StickC's USB-serial chip on macOS


@dataclass
class DeviceInfo:
    transport: str        # "serial" | "ble" | "wifi"
    address: str          # port path, BLE address, host:port
    description: str
    likely_node: bool


class Transport(ABC):
    name: str = "?"

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def write(self, data: bytes) -> None: ...

    @abstractmethod
    def read(self, timeout: float) -> bytes:
        """Return whatever arrived within timeout (possibly b"")."""

    @property
    @abstractmethod
    def is_open(self) -> bool: ...

    @property
    def bytes_per_second(self) -> float:
        """Rough link throughput, used to size timeouts."""
        return 10_000.0


class SerialTransport(Transport):
    name = "serial"
    READ_TIMEOUT = 0.05

    def __init__(self, port: str, baud: int = DEFAULT_BAUD) -> None:
        self.port = port
        self.baud = baud
        self._s: serial.Serial | None = None

    def open(self) -> None:
        # Plain open. Presetting DTR/RTS low before open() pulses the ESP32 auto-reset
        # circuit and can leave the chip in its ROM bootloader; a plain open does not reset it.
        # The read timeout is fixed here: changing it later reconfigures the port
        # (tcsetattr), which corrupts bytes in flight on macOS.
        self._s = serial.Serial(self.port, self.baud, timeout=self.READ_TIMEOUT)

    def close(self) -> None:
        if self._s:
            self._s.close()
            self._s = None

    def write(self, data: bytes) -> None:
        assert self._s, "transport not open"
        self._s.write(data)

    def read(self, timeout: float) -> bytes:
        """Waits up to READ_TIMEOUT (the timeout argument is advisory for serial)."""
        assert self._s, "transport not open"
        first = self._s.read(1)
        if not first:
            return b""
        return first + self._s.read(self._s.in_waiting)

    @property
    def is_open(self) -> bool:
        return self._s is not None and self._s.is_open

    @property
    def bytes_per_second(self) -> float:
        return self.baud / 10


class BleTransport(Transport):
    """BLE GATT link (see ble.py). address: BLE address (macOS: CoreBluetooth UUID) or the
    advertised name, e.g. "sensorium-C64A"."""

    name = "ble"

    def __init__(self, address: str) -> None:
        from .ble import BleLink     # imported lazily: serial-only use needs no bleak
        self.address = address
        self._link = BleLink(address)

    def open(self) -> None:
        self._link.open()

    def close(self) -> None:
        self._link.close()

    def write(self, data: bytes) -> None:
        self._link.write(data)

    def read(self, timeout: float) -> bytes:
        return self._link.read(timeout)

    @property
    def is_open(self) -> bool:
        return self._link.is_open

    @property
    def mtu(self) -> int:
        return self._link.mtu

    @property
    def bytes_per_second(self) -> float:
        # Conservative: used only to size fetch timeouts (missing chunks are re-requested).
        return 8_000.0


def discover(serial_ports: bool = True, ble: bool = False, ble_timeout: float = 4.0) -> list[DeviceInfo]:
    """Devices that could be a sensor node: USB serial ports and (if ble) BLE advertisers."""
    found: list[DeviceInfo] = []
    if serial_ports:
        for p in list_ports.comports():
            if p.vid is None:
                continue
            desc = " ".join(x for x in (p.description, p.manufacturer, p.product) if x)
            # M5 USB-serial bridges name themselves; ESP32-S3 boards use Espressif's native
            # USB (VID 0x303A), which is a sensor node once our firmware runs on it.
            likely = "m5" in desc.lower() or p.vid == ESPRESSIF_VID
            found.append(DeviceInfo("serial", p.device, desc or "usb serial", likely))
    if ble:
        from .ble import scan
        for f in scan(ble_timeout):
            rssi = f" rssi {f.rssi} dBm" if f.rssi is not None else ""
            found.append(DeviceInfo("ble", f.name or f.address, f"{f.name} ({f.address}){rssi}", True))
    found.sort(key=lambda d: not d.likely_node)
    return found


def open_transport(kind: str, address: str, **kw) -> Transport:
    if kind == "serial":
        return SerialTransport(address, kw.get("baud", DEFAULT_BAUD))
    if kind == "ble":
        return BleTransport(address)
    raise ValueError(f"unknown transport {kind!r}")
