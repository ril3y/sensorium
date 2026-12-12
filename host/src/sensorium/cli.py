"""Small CLI for bench use: sensorium [--port P | --ble [NAME]] list|hello|status|read|capture|raw|selftest|beep|text|view|name|power"""
from __future__ import annotations

import argparse
import json

from . import storage
from .client import DeviceClient
from .transport import DEFAULT_BAUD, discover, open_transport


def main() -> None:
    ap = argparse.ArgumentParser(prog="sensorium")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--ble", nargs="?", const="", metavar="NAME",
                    help="use BLE; optional advertised name/address (default: the only one in range)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    ls = sub.add_parser("list")
    ls.add_argument("--no-ble", action="store_true", help="skip the BLE scan")
    sub.add_parser("hello")
    sub.add_parser("status")
    sub.add_parser("selftest")
    c = sub.add_parser("capture")
    c.add_argument("--ms", type=int, default=1000)
    c.add_argument("--pre", type=int, default=0)
    c.add_argument("--outputs", default="stats,peaks,bands")
    c.add_argument("--fft", type=int, default=1024)
    c.add_argument("--bins", type=int, default=64)
    r = sub.add_parser("raw")
    r.add_argument("--ms", type=int, default=1000)
    r.add_argument("--format", default="wav")
    r.add_argument("--out")
    b = sub.add_parser("beep")
    b.add_argument("--hz", type=int, default=2000)
    b.add_argument("--ms", type=int, default=100)
    t = sub.add_parser("text", help="show a message banner on the device screen")
    t.add_argument("message")
    t.add_argument("--ms", type=int, default=5000, help="0 = until replaced")
    t.add_argument("--style", default="info", choices=["info", "ok", "warn", "error"])
    v = sub.add_parser("view", help="switch the device screen view")
    v.add_argument("name", choices=["level", "spectrum", "motion", "vibration"])
    sh = sub.add_parser("screenshot", help="save what the device screen shows as PNG")
    sh.add_argument("path", nargs="?", help="output file (default: a new file in the data folder)")
    sh.add_argument("--scale", type=int, default=2, help="enlarge by this factor (default 2)")
    rd = sub.add_parser("read", help="instantaneous sensor readings")
    rd.add_argument("sensors", nargs="*", help="sensor ids (default: all readable)")
    nm = sub.add_parser("name", help="set the device's stored name ('' clears)")
    nm.add_argument("label")
    pw = sub.add_parser("power", help="power off / restart / enter download mode")
    pw.add_argument("action", choices=["off", "restart", "download"])
    pw.add_argument("--wake", default="", help="comma list: timer,motion")
    pw.add_argument("--seconds", type=int, default=0)
    pw.add_argument("--motion-g", type=float, default=0.08)
    a = ap.parse_args()

    if a.cmd == "list":
        for d in discover(ble=not a.no_ble):
            print(("* " if d.likely_node else "  ") + f"{d.transport:6} {d.address}  {d.description}")
        return

    if a.ble is not None:
        addr = a.ble or next((d.address for d in discover(serial_ports=False, ble=True)), None)
        if not addr:
            ap.error("no BLE sensor node in range")
        transport = open_transport("ble", addr)
    else:
        port = a.port or next((d.address for d in discover() if d.likely_node), None)
        if not port:
            ap.error("no device found; pass --port or --ble")
        transport = open_transport("serial", port, baud=a.baud)
    with DeviceClient(transport) as dev:
        if a.cmd == "hello":
            out = dev.hello
        elif a.cmd == "status":
            out = dev.request("status")
        elif a.cmd == "selftest":
            out = dev.request("selftest")
        elif a.cmd == "capture":
            out = dev.capture(a.ms, a.pre, outputs=a.outputs.split(","), fft_size=a.fft, bins=a.bins)
        elif a.cmd == "raw":
            dev.capture(a.ms, 0, outputs=["stats"])
            samples, meta = dev.fetch()
            p = storage.save_raw(samples, meta["rate"], a.format, a.out, meta)
            out = {"path": str(p), "samples": len(samples), "rate": meta["rate"],
                   "crc_errors": dev.crc_errors}
        elif a.cmd == "beep":
            out = dev.request("output", beep={"hz": a.hz, "ms": a.ms})
        elif a.cmd == "text":
            out = dev.request("output", text=a.message, text_ms=a.ms, style=a.style)
        elif a.cmd == "view":
            out = dev.request("output", view=a.name)
        elif a.cmd == "screenshot":
            from .storage import save_screenshot
            rgb, meta = dev.screenshot()
            out = {"path": str(save_screenshot(rgb, a.path, a.scale, dev.hello["device"]["id"])),
                   "width": meta["width"], "height": meta["height"], "view": meta.get("view")}
        elif a.cmd == "read":
            out = dev.request("read", sensors=a.sensors or None)
        elif a.cmd == "name":
            out = dev.request("configure", device={"name": a.label})
        elif a.cmd == "power":
            wake = [w for w in a.wake.split(",") if w]
            out = dev.request("power", action=a.action, wake=wake, seconds=a.seconds or None,
                              motion_g=a.motion_g)
        print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
