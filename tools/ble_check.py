"""End-to-end BLE check: scan, connect, hello, status, a capture with on-device analysis,
a raw fetch (throughput), and a screen message. Run from a terminal that has Bluetooth
permission:  uv --directory host run python ../tools/ble_check.py [name-or-address]"""
import sys
import time

from sensorium.client import DeviceClient
from sensorium.transport import discover, open_transport

target = sys.argv[1] if len(sys.argv) > 1 else None
if target is None:
    found = discover(serial_ports=False, ble=True)
    print("scan:", [(d.address, d.description) for d in found])
    if not found:
        sys.exit("no BLE sensor node found")
    target = found[0].address

t0 = time.time()
t = open_transport("ble", target)
with DeviceClient(t) as c:
    print(f"connected to {target} in {time.time() - t0:.1f}s, mtu {t.mtu}, fw {c.hello['fw']}")
    c.request("output", text="Hello over BLE", style="ok", text_ms=5000)
    t1 = time.time()
    for _ in range(10):
        c.request("status")
    print(f"status round trip: {(time.time() - t1) / 10 * 1000:.0f} ms avg")
    r = c.capture(1000, 200, outputs=["stats", "peaks"], top_k=3)
    print("capture: rms", r["stats"]["rms_dbfs"], "dBFS, peaks", r["peaks"])
    c.capture(2000, 0, outputs=["stats"])
    t2 = time.time()
    samples, meta = c.fetch()
    dt = time.time() - t2
    print(f"fetch: {len(samples)} samples ({len(samples) * 2 / 1024:.0f} KiB) in {dt:.2f}s "
          f"= {len(samples) * 2 / dt / 1024:.1f} KiB/s, host crc errors {c.crc_errors}")
    s = c.request("status")
    print("device: dropped", s["mic"]["dropped"], "crc", s["crc_errors"], "heap", s["heap_free"],
          "transport", s["transport"])
print("BLE OK")
