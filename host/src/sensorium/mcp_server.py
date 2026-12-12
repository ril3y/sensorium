"""MCP server exposing sensor nodes as generic tools (docs/project-plan.md section 8).

One server, any number of nodes, any board: each node describes itself (hello), and tools
check requests against that description, so the server has no per-board code (devices.py).
Transport-agnostic: USB serial or BLE, same protocol. Results are compact; raw samples go
to files.
"""
from __future__ import annotations

from typing import Any, Literal

from mcp.server.mcpserver import Image, MCPServer

from . import storage
from .client import DeviceError
from .compare import compare_results
from .devices import Device, DeviceManager, auto_connect
from .transport import DEFAULT_BAUD

mcp = MCPServer(
    "sensorium",
    instructions=(
        "Physical-world sensor nodes (small ESP32 boards) for measuring real things: sound, "
        "motion/tilt, battery. Several nodes can be connected at once, over USB or BLE (no "
        "pairing); the tools behave the same on both.\n"
        "Boards differ: each node reports its own sensors, outputs and power features, so "
        "check before use. connect returns a summary per device; get_capabilities(device) has "
        "the full description (sensor ops, rates, ranges, limits).\n"
        "Selecting a device: every tool takes device= (id like sensorium-C64A, the user-set "
        "name, the port/address, or a board id like m5sticks3). It can be omitted when only "
        "one device is connected.\n"
        "Workflow: connect (no arguments connects every USB node, else the BLE nodes in range) "
        "-> read_sensors for instantaneous values (tilt, buttons, battery, sound level) -> "
        "capture for a time window with on-device analysis (stats, spectrum, peaks, bands) -> "
        "optionally get_raw (writes a file) or save_baseline / compare_to_baseline.\n"
        "Sensors that capture: sensor=\"mic\" (sound, levels in dBFS) and, where the board has "
        "a streaming IMU, sensor=\"imu\" (vibration: accel up to 1600 samples/s, results per "
        "axis x/y/z plus the orientation-free magnitude 'mag', in g, spectra in dB re 1 g, and "
        "velocity RMS in mm/s for machinery severity). The same analysis, raw and baseline "
        "tools work for both.\n"
        "Limits: captures run up to 60 s (analysis streams on the device); raw audio is kept "
        "up to limits.raw_max_ms (about 1.5 s on the StickC Plus, 2 minutes on the StickS3). "
        "pretrigger_ms includes audio from before the call, absorbing link latency.\n"
        "Watches (alerts): watch arms a rule the device checks by itself (sound level, motion, "
        "tilt, free fall, rotation, or silence with direction='below'); when it fires the device "
        "can show a banner, beep and run a capture. wait_for_alert returns triggers (with the "
        "capture's analysis); list_watches shows counts and live values. "
        "Buttons: button presses arrive as events; button_events returns them, or waits for "
        "one (e.g. 'press A when the machine is running'). "
        "output beeps (buzzer or speaker), drives an LED, shows a text banner or switches the "
        "screen view (level, spectrum, motion, vibration: whichever the board has); screenshot "
        "returns an image of what the screen shows. power can switch a node off and have it "
        "wake on a button, a timer or motion. Application logic belongs to the caller; the "
        "nodes only measure: take a baseline of the normal state before judging a reading. "
        "Sound levels are relative dBFS, not calibrated SPL."
    ),
)

devices = DeviceManager()

Output = Literal["stats", "spectrum", "peaks", "bands"]


def _dev(device: str | None) -> Device:
    return devices.get(device)


def _analysis_params(outputs, fft_size, bins, agg, top_k, min_hz, bands) -> dict:
    return {"outputs": list(outputs), "fft_size": fft_size, "bins": bins, "agg": agg,
            "top_k": top_k, "min_hz": min_hz, "bands": bands}


def _clean(resp: dict) -> dict:
    return {k: v for k, v in resp.items() if k not in ("ok", "cmd", "id")}


def _tag(d: Device, r: dict) -> dict:
    """Prefix results with which device produced them (matters with several connected)."""
    return {"device": d.id, **r}


# ---- devices -------------------------------------------------------------

@mcp.tool()
def list_devices(include_ble: bool = True, ble_timeout: float = 4.0) -> dict:
    """Connected devices (with a summary of their sensors) and devices that could be
    connected: USB serial ports, plus BLE nodes advertising nearby (scan takes ble_timeout
    seconds). Available entries with likely_node=true are probably sensor nodes; pass their
    address to connect."""
    out: dict[str, Any] = {
        "connected": [d.summary() for d in devices.all()],
        "available": [d.__dict__ for d in devices.candidates()],
    }
    if include_ble:
        try:
            out["available"] += [d.__dict__ for d in devices.candidates(serial_ports=False, ble=True,
                                                                        ble_timeout=ble_timeout)]
        except Exception as e:      # e.g. macOS Bluetooth permission missing
            out["ble_error"] = str(e)
    return out


def _guess_transport(address: str) -> str:
    return "serial" if address.startswith(("/dev/", "COM")) else "ble"


@mcp.tool()
def connect(address: str | None = None,
            transport: Literal["auto", "serial", "ble"] = "auto",
            baud: int = DEFAULT_BAUD) -> dict:
    """Connect to sensor nodes and return a summary of each (id, name, board, sensors with
    their ops, outputs, power features).

    address: a serial port (/dev/cu.usbserial-..., /dev/cu.usbmodem...), a BLE name
    (sensorium-XXXX) or BLE address. With no address, connects every USB node found; if
    there is none, the BLE nodes in range ("serial"/"ble" restrict the search). Devices
    already connected stay connected; the same node is never opened twice."""
    if address is None:
        done, failed = auto_connect(devices, transport)
        if not done and not failed and not devices.all():
            raise RuntimeError("no sensor nodes found (USB or BLE); see list_devices")
        out: dict[str, Any] = {"connected": [d.summary() for d in devices.all()]}
        if failed:
            out["failed"] = failed
        return out
    if transport == "auto":
        transport = _guess_transport(address)
    dev, new = devices.connect(transport, address, baud)
    return {"connected": [d.summary() for d in devices.all()],
            "this": dev.id, "already_connected": not new}


@mcp.tool()
def disconnect(device: str | None = None, all: bool = False) -> dict:
    """Close the connection to one device (or all=true for every device)."""
    if all:
        devices.disconnect_all()
    else:
        devices.disconnect(_dev(device))
    return {"connected": [d.id for d in devices.all()]}


@mcp.tool()
def get_capabilities(device: str | None = None) -> dict:
    """Full self-description of a device: identity (id, name, board, chip, wake reason),
    sensors (each with kind, part, ops: capture/read, rates, units, ranges, gain), outputs
    (led, beep kind, text, screen views), power (can power off; wake sources), links (USB,
    BLE name) and limits (capture_max_ms, raw_max_ms, pretrigger_max_ms, fft_sizes)."""
    d = _dev(device)
    return _tag(d, _clean(d.refresh()))


@mcp.tool()
def device_status(device: str | None = None) -> dict:
    """Uptime, heap (free, largest block, raw capture buffer size), the link the request came
    over, mic state and dropped-sample count, battery, wake reason, and the last capture's
    metadata. host_link shows how this server is connected (transport, address, BLE MTU)."""
    d = _dev(device)
    r = _clean(d.client.request("status"))
    r["host_crc_errors"] = d.client.crc_errors
    r["host_link"] = d.link()
    return _tag(d, r)


@mcp.tool()
def battery_status(device: str | None = None) -> dict:
    """Battery voltage, estimated %, charging state and USB power (as the board reports)."""
    d = _dev(device)
    r = d.client.request("status")
    return _tag(d, r.get("power", {"error": "board has no power monitor"}))


@mcp.tool()
def read_sensors(sensors: list[str] | None = None, avg_ms: int = 50, window_ms: int = 100,
                 device: str | None = None) -> dict:
    """Instantaneous readings from sensors with the "read" op (default: all of them):
      imu: accel_g [x,y,z], gyro_dps, g_total, pitch_deg/roll_deg (tilt from gravity, valid
           when still), temp_c; averaged over avg_ms.
      battery: voltage, %, charging, USB power.  buttons: pressed state of each button.
      mic: rms_dbfs / peak_dbfs of the last window_ms of sound.
      chip: temp_c (die temperature, ESP32-S3 only; runs warmer than the room), cpu_mhz,
           cpu_idle_mhz, fft backend, heap_free / psram_free.
    Sensor ids are those in get_capabilities sensors."""
    d = _dev(device)
    if sensors:
        for s in sensors:
            d.require_sensor(s, "read")
    r = d.client.request("read", sensors=sensors, avg_ms=avg_ms, window_ms=window_ms)
    return _tag(d, _clean(r))


@mcp.tool()
def configure(mic_rate: int | None = None, mic_gain_db: float | None = None,
              imu_accel_range_g: int | None = None, imu_gyro_range_dps: int | None = None,
              name: str | None = None, screen_brightness: int | None = None,
              screen_timeout_s: int | None = None, cpu_idle_mhz: Literal[80, 160, 240] | None = None,
              device: str | None = None) -> dict:
    """Configure a device. mic_rate: one of sensors.mic.rates (highest frequency analysed is
    rate/2; changing it clears the pre-trigger history). mic_gain_db: codec input gain
    within sensors.mic.gain_range_db (lower it if peaks reach 0 dBFS). imu_accel_range_g:
    2/4/8/16; imu_gyro_range_dps: 125-2000. name: a label stored on the device (e.g.
    "garage"), usable as the device selector; "" clears it.
    screen_brightness: 1-100, the level when the screen is on. screen_timeout_s: turn the
    screen off after this many seconds without a button press or host message (0 = never),
    to save battery; any button wakes it. Both are saved on the device and survive power
    off. To switch the screen off or on right now, use output(screen=...).
    cpu_idle_mhz: CPU clock after 3 s without work (80 saves the most battery; 240 = always
    full speed). Requests and captures always run at 240 MHz. Saved on the device;
    get_capabilities power.cpu lists the options, device_status cpu.seconds_at_mhz shows
    the effect."""
    d = _dev(device)
    req: dict[str, Any] = {}
    mic = {k: v for k, v in (("rate", mic_rate), ("gain_db", mic_gain_db)) if v is not None}
    imu = {k: v for k, v in (("accel_range_g", imu_accel_range_g),
                             ("gyro_range_dps", imu_gyro_range_dps)) if v is not None}
    if mic:
        d.require_sensor("mic", "capture")
        req["mic"] = mic
    if imu:
        d.require_sensor("imu", "read")
        req["imu"] = imu
    if name is not None:
        req["device"] = {"name": name}
    scr = {k: v for k, v in (("brightness", screen_brightness), ("timeout_s", screen_timeout_s)) if v is not None}
    if cpu_idle_mhz is not None:
        if "cpu" not in d.hello.get("power", {}):
            raise ValueError(f"{d.id} ({d.board}) has no CPU clock control")
        req["cpu"] = {"idle_mhz": cpu_idle_mhz}
    if scr:
        if "screen" not in d.hello.get("outputs", {}):
            raise ValueError(f"{d.id} ({d.board}) has no screen")
        req["screen"] = scr
    r = _clean(d.client.request("configure", **req))
    d.refresh()
    return _tag(d, r)


# ---- capture & analysis ---------------------------------------------------

@mcp.tool()
def capture(duration_ms: int = 1000, pretrigger_ms: int = 0,
            outputs: list[Output] = ["stats", "peaks", "bands"],
            fft_size: int | None = None, bins: int = 64, agg: Literal["max", "mean"] = "max",
            top_k: int = 5, min_hz: float | None = None,
            bands: list[list[float]] | None = None,
            save_raw: bool = False, raw_format: Literal["wav", "npy", "csv"] | None = None,
            sensor: Literal["mic", "imu"] = "mic", rate: int | None = None,
            channels: Literal["accel", "gyro", "both"] = "accel",
            device: str | None = None) -> dict:
    """Capture a sensor for duration_ms (up to 60000) and return analysis computed on the
    device while it captures. Check the device's sensors for which ones have ops "capture".

    sensor="mic" (sound): pretrigger_ms adds history from before the call. Results:
      stats (dc, rms, peak, crest, rms_dbfs, peak_dbfs), spectrum (dBFS, `bins` groups,
      agg max/mean), peaks (top_k above min_hz, default 20 Hz), bands (dBFS per [lo, hi]).
    sensor="imu" (vibration): rate one of sensors.imu.capture_rates (default 1600 Hz, so
      up to 800 Hz analysed); channels accel (default), gyro or both; no pretrigger.
      Results under "axes": x, y, z, mag (accel magnitude, orientation-free) [and gx, gy, gz],
      each with stats (mean, rms, peak in g or dps; rms is AC), peaks (hz, amp, db re 1 unit),
      bands (rms per band, default 2-10-50-200-500-1000 Hz), spectrum; plus
      velocity_rms_mm_s (10 Hz-1 kHz band, per axis and total; ISO 10816 severity).
    fft_size: 256-2048 (default: mic 1024, imu chosen from the capture length).
    Metadata includes rate, samples, dropped/fifo_overflows, markers, raw_complete.
    save_raw writes the raw part to a file (wav for mic, csv in g/dps for imu)."""
    d = _dev(device)
    d.require_sensor(sensor, "capture")
    params = _analysis_params(outputs, fft_size, bins, agg, top_k, min_hz, bands)
    if sensor != "mic":
        params.update(sensor=sensor, rate=rate, channels=channels)
    r = _clean(d.client.capture(duration_ms, pretrigger_ms, **params))
    d.last_request = {"duration_ms": duration_ms, "pretrigger_ms": pretrigger_ms, **params}
    if save_raw:
        r["raw"] = get_raw(raw_format, device=d.id)
    return _tag(d, r)


def _new_capture_params(sensor: str, rate: int | None, channels: str) -> dict:
    return {} if sensor == "mic" else {"sensor": sensor, "rate": rate, "channels": channels}


@mcp.tool()
def get_spectrum(fft_size: int | None = None, bins: int = 128, agg: Literal["max", "mean"] = "max",
                 new_capture_ms: int | None = None, sensor: Literal["mic", "imu"] = "mic",
                 rate: int | None = None, channels: Literal["accel", "gyro", "both"] = "accel",
                 device: str | None = None) -> dict:
    """Spectrum and peaks of the last capture (whichever sensor took it), or of a new capture
    of `sensor` if new_capture_ms is given. Re-analysing needs no new capture: bins/peaks/bands
    can always change; a different fft_size works only if the whole capture fit in the raw
    buffer. mic: dBFS; imu: per axis, dB re 1 g (or 1 dps)."""
    d = _dev(device)
    p = _analysis_params(["spectrum", "peaks"], fft_size, bins, agg, 5, None, None)
    if new_capture_ms:
        p.update(_new_capture_params(sensor, rate, channels))
        return _tag(d, _clean(d.client.capture(new_capture_ms, 0, **p)))
    return _tag(d, _clean(d.client.request("analyze", **p)))


@mcp.tool()
def get_stats(bands: list[list[float]] | None = None, fft_size: int | None = None,
              new_capture_ms: int | None = None, sensor: Literal["mic", "imu"] = "mic",
              rate: int | None = None, channels: Literal["accel", "gyro", "both"] = "accel",
              device: str | None = None) -> dict:
    """Time-domain stats plus band levels for the last capture (or a new one of `sensor`).
    imu results also include velocity_rms_mm_s."""
    d = _dev(device)
    p = _analysis_params(["stats", "bands"], fft_size, 64, "max", 5, None, bands)
    if new_capture_ms:
        p.update(_new_capture_params(sensor, rate, channels))
        return _tag(d, _clean(d.client.capture(new_capture_ms, 0, **p)))
    return _tag(d, _clean(d.client.request("analyze", **p)))


@mcp.tool()
def get_raw(format: Literal["wav", "npy", "csv"] | None = None, path: str | None = None,
            device: str | None = None) -> dict:
    """Download the last capture's raw data into a file (not returned inline).
    Default format: wav for mic, csv for imu (columns t_s, ax_g, ay_g, az_g[, gx_dps, ...],
    in physical units). npy keeps raw int16 (frames x channels); the .json sidecar has the
    scale. Returns path, frame count, rate, duration. Captures longer than the device's raw
    buffer return their first part (complete=false)."""
    d = _dev(device)
    samples, meta = d.client.fetch()
    st = d.client.request("status").get("capture", {})
    # Scale, channel names, timestamps and markers come from status: make sure it still
    # describes the capture just downloaded (a watch or another link may have replaced it).
    if st.get("id") != meta.get("capture_id"):
        raise DeviceError("a new capture replaced the downloaded one before its details were "
                          "read; call get_raw again")
    sensor = meta.get("sensor", "mic")
    format = format or ("wav" if sensor == "mic" else "csv")
    info = {"device": d.id, "board": d.board, "sensor": sensor,
            "part": d.sensors.get(sensor, {}).get("part"),
            "capture_id": meta["capture_id"], "rate": meta["rate"], "samples": int(len(samples)),
            "capture_samples": meta.get("capture_samples", int(len(samples))),
            "complete": int(len(samples)) >= meta.get("capture_samples", 0),
            "format": "s16le", "t0_us": st.get("t0_us"), "markers": st.get("markers", [])}
    if sensor == "mic":
        info["dropped"] = st.get("dropped")
    else:
        names = st.get("channels") or ["ax", "ay", "az", "gx", "gy", "gz"][:meta.get("channels", 3)]
        info["channel_names"] = names
        info["units"] = ["g" if n.startswith("a") else "dps" for n in names]
        info["scale"] = [st.get("accel_lsb_per_g") if n.startswith("a") else st.get("gyro_lsb_per_dps")
                         for n in names]
        info["fifo_overflows"] = st.get("fifo_overflows")
    p = storage.save_raw(samples, meta["rate"], format, path, info)
    return {"path": str(p), **info, "duration_s": round(len(samples) / meta["rate"], 3)}


def _baseline_meta(d: Device, sensor: str = "mic") -> dict:
    m = {"device": d.id, "name": d.name, "board": d.board, "sensor": sensor,
         "part": d.sensors.get(sensor, {}).get("part")}
    if sensor == "mic":
        m["mic_gain_db"] = d.sensors.get("mic", {}).get("gain_db")
    return m


@mcp.tool()
def save_baseline(name: str, duration_ms: int = 2000, fft_size: int | None = None, bins: int = 128,
                  bands: list[list[float]] | None = None, note: str = "",
                  use_last_capture: bool = False, sensor: Literal["mic", "imu"] = "mic",
                  rate: int | None = None, channels: Literal["accel", "gyro", "both"] = "accel",
                  device: str | None = None) -> dict:
    """Capture `sensor` (or reuse the last capture) and store its stats, spectrum, peaks and
    bands (imu: per axis, plus velocity) on the host under `name`, for compare_to_baseline.
    Records which device, board and sensor part produced it. A machine's "known good"
    vibration or sound signature is the typical use."""
    d = _dev(device)
    p = _analysis_params(["stats", "spectrum", "peaks", "bands"], fft_size, bins, "max", 8, None, bands)
    if use_last_capture:
        r = d.client.request("analyze", **p)
        sensor = r["capture"].get("sensor", "mic")
        if sensor != "mic":
            p.update(sensor=sensor, rate=r["capture"]["rate"],
                     channels="both" if len(r["capture"].get("channels", [])) == 6 else "accel")
    else:
        p.update(_new_capture_params(sensor, rate, channels))
        r = d.client.capture(duration_ms, 0, **p)
    p = {k: v for k, v in p.items() if v is not None}
    p["fft_size"] = r["config"]["fft_size"]   # compare with exactly the same analysis
    req = {**p, "duration_ms": r["capture"]["duration_ms"]}
    path = storage.save_baseline(name, _clean(r), req, note, source=_baseline_meta(d, sensor))
    out = {"saved": str(path), "name": name, "device": d.id, "sensor": sensor, "capture": r["capture"]}
    if "axes" in r:
        out["velocity_rms_mm_s"] = r.get("velocity_rms_mm_s")
        out["axes"] = {k: {"stats": v.get("stats"), "peaks": v.get("peaks")} for k, v in r["axes"].items()}
    else:
        out.update(stats=r.get("stats"), bands=r.get("bands"), peaks=r.get("peaks"))
    return out


@mcp.tool()
def compare_to_baseline(name: str, use_last_capture: bool = False,
                        peak_tol_hz: float | None = None, device: str | None = None) -> dict:
    """Capture with the baseline's exact settings and sensor (or re-analyse the last capture)
    and compare: stat deltas, per-band dB deltas, spectrum difference/correlation,
    matched/new/missing peaks (imu: per axis, plus velocity ratios). Warns when the baseline
    came from a different board, sensor part or gain (absolute levels then differ)."""
    d = _dev(device)
    b = storage.load_baseline(name)
    req = dict(b["request"])
    dur = int(req.pop("duration_ms", 2000))
    sensor = req.get("sensor", "mic")
    if use_last_capture:
        an = {k: v for k, v in req.items() if k not in ("sensor", "rate", "channels")}
        cur = d.client.request("analyze", **an)
        if cur["capture"].get("sensor", "mic") != sensor:
            raise ValueError(f"last capture is from {cur['capture'].get('sensor')}, baseline is {sensor}")
    else:
        cur = d.client.capture(dur, 0, **req)
    cur = _clean(cur)
    out = {"baseline": name, "baseline_saved_at": b.get("saved_at"), "device": d.id, "sensor": sensor,
           "capture": cur["capture"], "comparison": compare_results(b["result"], cur, peak_tol_hz)}
    src, now = b.get("source") or {}, _baseline_meta(d, sensor)
    src.setdefault("part", src.get("mic"))   # baselines saved before multi-sensor support
    diffs = [k for k in ("board", "part", "mic_gain_db") if src.get(k) is not None and src.get(k) != now.get(k)]
    if diffs:
        out["warning"] = (f"baseline recorded with different {', '.join(diffs)} "
                          f"({ {k: src.get(k) for k in diffs} } vs { {k: now.get(k) for k in diffs} }); "
                          "absolute levels are not comparable, spectral shape mostly is")
    return out


@mcp.tool()
def list_baselines() -> list[dict]:
    """Baselines stored on this host (with the device/board that recorded each)."""
    return storage.list_baselines()


@mcp.tool()
def mark(label: str = "", device: str | None = None) -> dict:
    """Insert an event marker at 'now'. Captures that span it report it (label, t_ms)."""
    d = _dev(device)
    return _tag(d, _clean(d.client.request("mark", label=label)))


# ---- outputs & power ------------------------------------------------------

@mcp.tool()
def output(
    led: bool | None = None,
    beep_hz: int | None = None,
    beep_ms: int = 100,
    text: str | None = None,
    text_ms: int = 5000,
    style: str = "info",
    view: str | None = None,
    screen: Literal["on", "off"] | None = None,
    device: str | None = None,
) -> dict:
    """Drive generic outputs on a device (see get_capabilities outputs for what exists).

    led: status LED on/off. beep_hz/beep_ms: tone on the buzzer or speaker (max 2000 ms;
    a speaker tone must be below half the mic rate, as it shares the codec clock).
    text: message banner on the screen (up to 80 chars; "" clears it), shown for text_ms
    milliseconds (0 = until replaced), style info|ok|warn|error.
    view: main screen view: "level" (mic level meter), "spectrum" (live mic spectrum),
    "motion" (tilt ball and x/y/z accel bars) or "vibration" (live accel spectrum and
    velocity RMS). get_capabilities outputs.views lists the ones this board has.
    screen: "off" turns the display (backlight) off to save battery until a button press,
    a text message, a view change or screen="on". For an automatic idle timeout and the
    brightness, see configure(screen_timeout_s=..., screen_brightness=...)."""
    d = _dev(device)
    req: dict[str, Any] = {}
    if led is not None:
        req["led"] = led
    if beep_hz:
        req["beep"] = {"hz": beep_hz, "ms": beep_ms}
    if text is not None:
        req.update(text=text, text_ms=text_ms, style=style)
    if view is not None:
        req["view"] = view
    if screen is not None:
        req["screen"] = screen
    return _tag(d, _clean(d.client.request("output", **req)))


@mcp.tool()
def screenshot(save: bool = False, path: str | None = None, scale: int = 2,
               device: str | None = None) -> list:
    """Look at the device's screen: returns the image of what it currently shows (the
    active view, any text banner), even while the backlight is off. Use it to check what a
    person standing at the device sees. scale enlarges the small screen (nearest
    neighbour). save=True (or a path) also writes a PNG and reports where.
    get_capabilities outputs.screenshot says whether the board supports it."""
    d = _dev(device)
    rgb, meta = d.client.screenshot()
    png = storage.png_bytes(rgb, max(1, min(scale, 8)))
    info = {"device": d.name, "width": meta["width"], "height": meta["height"], "view": meta.get("view")}
    if save or path:
        info["path"] = str(storage.save_screenshot(rgb, path, max(1, min(scale, 8)), d.name))
    return [Image(data=png, format="png"), info]


@mcp.tool()
def power(action: Literal["off", "restart"], wake: list[Literal["button", "timer", "motion"]] | None = None,
          seconds: int = 0, motion_g: float = 0.08, motion_ms: int = 60,
          device: str | None = None) -> dict:
    """Power a device off or restart it. Only on boards with power.off in get_capabilities.

    off: the device shuts down completely (lowest drain) and wakes on its power button,
    plus each source in `wake` that power.wake lists: "timer" after `seconds`, "motion"
    when the IMU feels more than motion_g of movement lasting motion_ms, and USB plug-in
    where listed. Motion sensitivity (power.motion lists the ranges): motion_g 0.01-1.0
    (lower = more sensitive; 0.08 wakes on picking it up, ~0.3 needs a firm shake),
    motion_ms 20-10000 (how long the motion must last; raise it to ignore bumps).
    The device disconnects; call connect again after it wakes (BLE nodes re-advertise).
    restart: reboots the firmware (the link drops for a few seconds)."""
    d = _dev(device)
    if action == "off":
        pw = d.hello.get("power", {})
        if not pw.get("off"):
            raise ValueError(f"{d.id} ({d.board}) cannot power itself off")
        bad = [w for w in (wake or []) if w not in pw.get("wake", [])]
        if bad:
            raise ValueError(f"{d.id} cannot wake on {bad}; supported: {pw.get('wake')}")
    req: dict[str, Any] = {"action": action}
    if action == "off":
        req.update(wake=list(wake or []), motion_g=motion_g, motion_ms=motion_ms)
        if seconds:
            req["seconds"] = seconds
    r = _clean(d.client.request("power", **req))
    devices.disconnect(d)
    return _tag(d, {**r, "disconnected": True})


@mcp.tool()
def button_events(wait_s: float = 0, button: str | None = None,
                  action: Literal["press", "release", "long"] | None = None,
                  device: str | None = None) -> dict:
    """Button presses on a device since the last call (they queue while you do other work).

    Each event: button (e.g. "A", "B", "power"), action, held_ms (release/long),
    uptime_ms (device clock), host_time (unix seconds). Actions: press, release, long (fires
    once when held 1 s). On boards with a power button ("power" in the names), a double
    click of it also powers the device off.
    wait_s > 0: if no matching event is queued, wait up to that long for one and return it
    (e.g. ask the user to press A, then wait). button/action filter which events count.
    Returned events are removed from the queue."""
    d = _dev(device)
    btn = d.hello.get("sensors", {}).get("buttons")
    if not btn:
        raise ValueError(f"{d.id} ({d.board}) has no buttons")

    def ok(e: dict) -> bool:
        return (button is None or e.get("button") == button) and (action is None or e.get("action") == action)

    got = d.client.take_events(kind="button", match=ok)
    if not got and wait_s > 0:
        e = d.client.wait_event(min(wait_s, 300), kind="button", match=ok)
        got = [e] if e else []
    clean = [{k: v for k, v in e.items() if k != "event"} for e in got]
    return _tag(d, {"events": clean, "timed_out": bool(wait_s > 0 and not got)})


WatchMetric = Literal["level_db", "peak_db", "motion_g", "accel_g", "tilt_deg", "rotation_dps"]


@mcp.tool()
def watch(metric: WatchMetric, threshold: float, direction: Literal["above", "below"] = "above",
          window_ms: int | None = None, for_ms: int = 0, holdoff_ms: int = 2000,
          hysteresis: float | None = None, repeat: bool = True, name: str = "",
          capture_ms: int = 0, pretrigger_ms: int = 0, capture_sensor: Literal["mic", "imu"] | None = None,
          capture_outputs: list[Output] = ["stats", "peaks"], capture_rate: int | None = None,
          capture_channels: Literal["accel", "gyro", "both"] = "accel",
          show_alert: bool = True, beep_hz: int = 0, device: str | None = None) -> dict:
    """Arm a trigger that the device checks by itself (50 times a second), whether or not
    anything is polling. Up to watch.max rules per device (see get_capabilities watch).

    metric (unit): level_db (mic RMS, dBFS), peak_db (mic peak, dBFS), motion_g (movement
    with gravity removed, g), accel_g (total acceleration incl. gravity, g; below ~0.3 =
    free fall, above ~2 = impact), tilt_deg (degrees away from the orientation the device
    had when the watch was armed: "it was knocked over / moved"; remove_watch(rebase=True)
    takes the current orientation as the new reference), rotation_dps (gyro, deg/s).
    direction: "above" fires when the value exceeds threshold; "below" when it drops under
    it (e.g. level_db below -60 for_ms=5000: the machine went quiet).
    window_ms: averaging/peak window (defaults per metric). for_ms: the condition must hold
    this long. holdoff_ms: minimum time between triggers. hysteresis: how far the value
    must come back before the rule re-arms (defaults per metric). repeat=False: fire once.
    On trigger: show_alert shows a banner (and wakes the screen); beep_hz > 0 beeps;
    capture_ms > 0 runs a capture (capture_ms + pretrigger_ms at most 3000) of capture_sensor (default: the watched
    sensor) with capture_outputs; for the mic, pretrigger_ms includes sound from before the
    trigger. Requests wait while a triggered capture runs.
    Then call wait_for_alert. Rules are kept in device RAM (lost on restart/power-off)."""
    d = _dev(device)
    req: dict[str, Any] = {"action": "add", "metric": metric, "threshold": threshold,
                           "direction": direction, "for_ms": for_ms, "holdoff_ms": holdoff_ms,
                           "repeat": repeat, "name": name,
                           "alert": {"show": show_alert, "beep_hz": beep_hz}}
    if window_ms is not None:
        req["window_ms"] = window_ms
    if hysteresis is not None:
        req["hysteresis"] = hysteresis
    if capture_ms:
        cap: dict[str, Any] = {"duration_ms": capture_ms, "outputs": list(capture_outputs)}
        if capture_sensor:
            cap["sensor"] = capture_sensor
        if pretrigger_ms:
            cap["pretrigger_ms"] = pretrigger_ms
        if capture_rate:
            cap["rate"] = capture_rate
        if (capture_sensor or ("mic" if metric in ("level_db", "peak_db") else "imu")) == "imu":
            cap["channels"] = capture_channels
        req["capture"] = cap
    return _tag(d, _clean(d.client.request("watch", **req)))


@mcp.tool()
def list_watches(device: str | None = None) -> dict:
    """Armed watches on a device with their live value, trigger count, last trigger
    (ms ago, value) and whether each is armed (re-arms after the value returns past the
    hysteresis band)."""
    d = _dev(device)
    return _tag(d, _clean(d.client.request("watch", action="list")))


@mcp.tool()
def remove_watch(watch_id: int | None = None, all: bool = False, rebase: bool = False,
                 device: str | None = None) -> dict:
    """Remove one watch by id, or all=True to remove every watch on the device.
    rebase=True removes nothing: tilt watches take the current orientation as their new
    reference (after the device was deliberately moved)."""
    d = _dev(device)
    if rebase:
        return _tag(d, _clean(d.client.request("watch", action="rebase")))
    if all:
        return _tag(d, _clean(d.client.request("watch", action="clear")))
    if watch_id is None:
        raise ValueError("give watch_id or all=True")
    return _tag(d, _clean(d.client.request("watch", action="remove", id=watch_id)))


@mcp.tool()
def wait_for_alert(wait_s: float = 60, watch_id: int | None = None, device: str | None = None) -> dict:
    """Triggers from armed watches since the last call (they queue while you do other
    work), or wait up to wait_s for the next one. Each alert: watch id/name, metric, value,
    threshold, count, uptime_ms, host_time, and, if the watch captures, capture_result
    (the capture's analysis, as from capture()). watch_id filters to one watch.
    Returned alerts are removed from the queue."""
    d = _dev(device)

    def mine(e: dict) -> bool:
        return watch_id is None or e.get("watch") == watch_id

    got = d.client.take_events(kind="trigger", match=mine)
    if not got and wait_s > 0:
        e = d.client.wait_event(min(wait_s, 3600), kind="trigger", match=mine)
        got = [e] if e else []
    out = []
    for e in got:
        a = {k: v for k, v in e.items() if k not in ("event", "capture")}
        if e.get("capture"):
            r = d.client.wait_event(e.get("capture_ms", 3000) / 1000 + 4, kind="trigger_capture",
                                    match=lambda x, e=e: x.get("watch") == e.get("watch")
                                    and x.get("trigger") == e.get("count"))
            if r is None:
                a["capture_error"] = "capture result did not arrive"
            elif "error" in r:
                a["capture_error"] = r["error"]
            else:
                a["capture_result"] = r.get("result") or {
                    "capture": r.get("capture"),
                    "note": "result too large for an event. get_spectrum/get_stats analyze the "
                            "device's latest capture: use them only if status capture.id still "
                            "equals this capture's id"}
        out.append(a)
    return _tag(d, {"alerts": out, "timed_out": bool(wait_s > 0 and not got)})


@mcp.tool()
def selftest(device: str | None = None) -> dict:
    """Hardware check: I2C scan and presence/identity of each sensor."""
    d = _dev(device)
    return _tag(d, _clean(d.client.request("selftest")))


def main() -> None:
    mcp.run()


if __name__ == "__main__":
    main()
