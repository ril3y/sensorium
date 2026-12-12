"""Several sensor nodes behind one MCP server.

The server holds no per-board knowledge. Each node describes itself in its hello reply
(device id and name, sensors and what each supports, outputs, power features, limits), and
tools check requests against that description. A new board therefore needs firmware only.

Devices are keyed by the stable id from hello ("sensorium-XXXX", also the BLE name), so the
same node is recognised over USB and BLE. Tools take an optional `device` selector: the id,
the user-set name, the address/port, or a board id when only one such board is connected.
With exactly one device connected, the selector can be omitted.
"""
from __future__ import annotations

import threading
from dataclasses import dataclass, field
from typing import Any

from .client import DeviceClient
from .transport import DEFAULT_BAUD, DeviceInfo, discover, open_transport


@dataclass
class Device:
    client: DeviceClient
    transport: str
    address: str
    hello: dict
    mtu: int | None = None
    last_request: dict = field(default_factory=dict)   # last capture params (baselines)

    @property
    def id(self) -> str:
        return self.hello.get("device", {}).get("id") or self.address

    @property
    def name(self) -> str:
        return self.hello.get("device", {}).get("name") or self.id

    @property
    def board(self) -> str:
        return self.hello.get("device", {}).get("board") or self.hello.get("board", {}).get("id", "?")

    @property
    def sensors(self) -> dict:
        s = self.hello.get("sensors", {})
        # Firmware before 0.4 listed every sensor with a "present" flag.
        return {k: v for k, v in s.items() if isinstance(v, dict) and v.get("present", True)}

    def refresh(self) -> dict:
        self.hello = self.client.request("hello")
        return self.hello

    def link(self) -> dict:
        d = {"transport": self.transport, "address": self.address}
        if self.mtu:
            d["mtu"] = self.mtu
        return d

    def summary(self) -> dict:
        dev = self.hello.get("device", {})
        return {
            "id": self.id, "name": self.name, "board": self.board,
            "board_name": dev.get("board_name") or self.hello.get("board", {}).get("name"),
            "fw": self.hello.get("fw"), "link": self.link(),
            "sensors": {k: {"kind": v.get("kind"), "part": v.get("part") or v.get("chip"),
                            "ops": v.get("ops", [])} for k, v in self.sensors.items()},
            "outputs": [k for k, v in self.hello.get("outputs", {}).items() if v is True],
            "power": self.hello.get("power", {}),
        }

    def require_sensor(self, sensor: str, op: str) -> dict:
        s = self.sensors.get(sensor)
        if s is None:
            raise ValueError(f"{self.id} ({self.board}) has no '{sensor}' sensor; it has: "
                             f"{sorted(self.sensors)}")
        ops = s.get("ops")
        if ops is not None and op not in ops:
            can = [k for k, v in self.sensors.items() if op in v.get("ops", [])]
            raise ValueError(f"'{sensor}' on {self.id} does not support {op}; sensors that do: {can}")
        return s


class DeviceManager:
    def __init__(self) -> None:
        self._devices: dict[str, Device] = {}
        self._lock = threading.Lock()

    # ---- lookup ----------------------------------------------------------
    def all(self) -> list[Device]:
        return list(self._devices.values())

    def get(self, selector: str | None = None) -> Device:
        devs = self.all()
        if not devs:
            raise RuntimeError("no device connected; call connect (or list_devices) first")
        if selector is None:
            if len(devs) == 1:
                return devs[0]
            raise ValueError("several devices are connected; pass device= one of "
                             f"{[(d.id, d.name, d.board) for d in devs]}")
        s = selector.lower()
        for d in devs:
            if s in (d.id.lower(), d.name.lower(), d.address.lower()):
                return d
        by_board = [d for d in devs if d.board.lower() == s]
        if len(by_board) == 1:
            return by_board[0]
        raise ValueError(f"no connected device matches {selector!r}; connected: "
                         f"{[(d.id, d.name, d.board) for d in devs]}")

    def find(self, address: str) -> Device | None:
        a = address.lower()
        return next((d for d in self.all() if a in (d.address.lower(), d.id.lower(), d.name.lower())), None)

    # ---- connect / disconnect -------------------------------------------
    def connect(self, transport: str, address: str, baud: int = DEFAULT_BAUD) -> tuple[Device, bool]:
        """Open a link and say hello. Returns (device, new). A node already connected over
        another link is not opened twice: the existing connection is returned."""
        existing = self.find(address)
        if existing:
            return existing, False
        t = open_transport(transport, address, baud=baud)
        c = DeviceClient(t)
        hello = c.open()
        dev = Device(c, transport, address, hello, getattr(t, "mtu", None) if transport == "ble" else None)
        with self._lock:
            if dev.id in self._devices:          # same node, other link
                c.close()
                return self._devices[dev.id], False
            self._devices[dev.id] = dev
        return dev, True

    def disconnect(self, dev: Device) -> None:
        with self._lock:
            self._devices.pop(dev.id, None)
        try:
            dev.client.close()
        except Exception:
            pass

    def disconnect_all(self) -> None:
        for d in self.all():
            self.disconnect(d)

    # ---- discovery -------------------------------------------------------
    def candidates(self, serial_ports: bool = True, ble: bool = False,
                   ble_timeout: float = 4.0) -> list[DeviceInfo]:
        """Discoverable links not already connected."""
        out = []
        for info in discover(serial_ports=serial_ports, ble=ble, ble_timeout=ble_timeout):
            if self.find(info.address) is None:
                out.append(info)
        return out


def auto_connect(mgr: DeviceManager, transport: str = "auto",
                 ble_timeout: float = 4.0) -> tuple[list[Device], list[dict[str, Any]]]:
    """Connect every likely USB node; if there is none (and BLE is allowed), the BLE nodes
    in range. Returns (connected, failures)."""
    done: list[Device] = []
    failed: list[dict[str, Any]] = []
    cands: list[DeviceInfo] = []
    if transport in ("auto", "serial"):
        cands = [d for d in mgr.candidates() if d.likely_node]
    if not cands and transport in ("auto", "ble"):
        cands = mgr.candidates(serial_ports=False, ble=True, ble_timeout=ble_timeout)
    for info in cands:
        try:
            dev, _ = mgr.connect(info.transport, info.address)
            done.append(dev)
        except Exception as e:          # e.g. a port that isn't a sensor node
            failed.append({"transport": info.transport, "address": info.address, "error": str(e)})
    return done, failed
