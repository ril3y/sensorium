# AGENTS.md: using Sensorium from an agent

This file teaches an AI agent how to use Sensorium sensor nodes: small ESP32 boards that
measure the physical world (sound, vibration, motion, tilt, buttons, battery) and report it
over USB or Bluetooth LE. Read it before calling the tools. If you are changing the code in
this repository rather than using a device, skip to [Working on this repository](#working-on-this-repository).

**The one rule:** the device only measures. It knows nothing about motors, doors or fish.
You decide what a measurement means, so take a baseline of the normal state before you
judge anything.

---

## 1. Getting connected

### Through MCP (the normal way)

The MCP server is `sensorium-mcp` in the `host/` folder. Register it once:

```sh
claude mcp add sensorium -- uv --directory /path/to/sensorium/host run sensorium-mcp
```

Any MCP client works the same way: the command is `uv --directory <repo>/host run sensorium-mcp`
over stdio. Then, in a session:

1. `connect()` with no arguments connects every node on USB. If none is plugged in, it
   connects the Bluetooth nodes in range. It returns a summary of each device.
2. `get_capabilities(device)` describes one device in full: sensors, rates, ranges,
   outputs, power features and limits. **Boards differ. Check before you assume a sensor.**
3. Call the measurement tools. Every tool takes `device=`; you can leave it out when only one
   device is connected.

`device=` accepts any of: the id (`sensorium-B1AD`, also its Bluetooth name), a name the
user stored with `configure(name="garage")`, the serial port or BLE address, or the board
id (`m5sticks3`).

### USB or Bluetooth?

| | USB | Bluetooth LE |
|---|---|---|
| Setup | plug in the cable | nothing: no pairing; the node advertises as `sensorium-XXXX` |
| Speed | ~75 KiB/s raw download | ~20–30 KiB/s; ~50–65 ms per request |
| Range | the cable | a room (−30 dBm next to it, usable to about −85 dBm) |
| Use when | on the bench, large raw downloads | the node is on a machine, a door, a pet bowl |

Both links run the same protocol: every tool behaves the same, and a node can be on USB
and Bluetooth at once. Only one Bluetooth host can connect to a node at a time.

`list_devices()` shows what is plugged in and what is advertising nearby (`likely_node=true`
marks Sensorium nodes). `connect(address="sensorium-B1AD")` picks one; `transport="ble"` or
`"serial"` restricts the search.

### Things that bite

- **macOS Bluetooth permission.** The app running the MCP server (your terminal, IDE or
  agent app) needs Bluetooth permission in System Settings > Privacy & Security >
  Bluetooth. Without it the server raises a `PermissionError`; USB still works.
- **One owner per serial port.** While the MCP server has a node open over USB, the
  `sensorium` CLI or another MCP server process cannot open the same port. Disconnect first,
  or use Bluetooth for the second client.
- **After `power(action="off")` or a restart** the link drops. Call `connect` again once the
  device is awake (Bluetooth nodes re-advertise by themselves).

---

## 2. What the device can sense

Check `get_capabilities().sensors`. Each sensor lists its `ops`: `read` (an instant value)
and/or `capture` (a time window with analysis).

| Sensor | `read` gives | `capture` gives | Boards |
|---|---|---|---|
| `mic` | sound level now (`rms_dbfs`, `peak_dbfs`) | sound: stats, spectrum, peaks, bands, raw audio | all |
| `imu` | accel (g), gyro (°/s), total g, pitch and roll, IMU temperature | vibration: per-axis and magnitude stats, spectra, peaks, bands, velocity RMS | StickS3 (the StickC Plus SE has none) |
| `battery` | voltage, %, charging, USB power | | all |
| `buttons` | which buttons are held | (presses arrive as events, see `button_events`) | all |
| `chip` | die temperature (S3), CPU clock, free memory, FFT backend | | all |

### Units you will see

- **dBFS** (sound): decibels relative to the loudest the mic can record. 0 is the maximum;
  more negative is quieter. On the StickS3 a quiet room reads about −55 to −50 dBFS, speech
  nearby about −35 to −25, and a clap near the device reaches peaks above −10. These are not
  calibrated SPL. Compare against your own baseline, not against absolute numbers.
- **g** (acceleration): 1 g is gravity. A still device reads `g_total` ≈ 1.0. `motion_g` and
  vibration stats remove gravity.
- **Velocity RMS, mm/s** (vibration severity, 10 Hz–1 kHz). For small machines (ISO 10816
  class I): below 0.71 good, 0.71–1.8 acceptable, 1.8–4.5 unsatisfactory, above 4.5
  unacceptable. Only meaningful with the device firmly attached to the machine.
- **Crest factor** (peak ÷ RMS): about 1.4 for a pure tone; high values (above 5) mean
  impacts, clicks or knocks.

---

## 3. The tools, by job

### Look now: `read_sensors`

Instant values, about 0.1 s. Use them for "is it tilted", "is the button held", "how
loud is it right now", "battery left".

```
read_sensors(sensors=["imu", "mic"])
```

### Measure a window: `capture`

`capture(duration_ms, sensor="mic"|"imu", outputs=[...])` records for up to 60 s and analyses
**on the device while recording**, returning compact numbers rather than samples.

- `outputs`: `stats` (rms, peak, crest), `peaks` (strongest frequencies), `bands` (energy per
  frequency band you choose), `spectrum` (`bins` values; ask only when you need the shape).
- **Sound** (`sensor="mic"`): `pretrigger_ms` includes sound from *before* the call (up to
  8 s on the StickS3). Use it when you react to something that already happened, or to absorb
  link delay. `configure(mic_rate=...)` sets the sample rate; frequencies up to rate/2 are
  analysed (16 kHz default, so up to 8 kHz; use 48000 for high-pitched sources).
- **Vibration** (`sensor="imu"`): `rate` up to 1600 samples/s (so up to 800 Hz). Results are
  per axis `x`, `y`, `z`, plus `mag` (orientation-free), and `velocity_rms_mm_s`.
  `channels="both"` adds the gyro.
- Every result carries `rate`, `samples` and `dropped`. If `dropped > 0`, say so.

After a capture, `get_spectrum` and `get_stats` re-analyse it with different bins, bands or
peaks without recording again.

### Get the raw data: `get_raw`

Writes the last capture to a file (WAV for sound, CSV in g for vibration, or NPY) and
returns the **path**. Samples are never put into your context. Raw data is kept for the first
part of long captures (about 130 s of audio on the StickS3, about 1.5 s on the StickC Plus);
`complete=false` tells you it was cut.

### Is it normal? `save_baseline` / `compare_to_baseline`

Record "normal" once with `save_baseline(name="fan-ok", duration_ms=3000, sensor=...)`. Later,
`compare_to_baseline("fan-ok")` repeats the exact settings and reports level changes, per-band
dB deltas, spectrum correlation, and new or missing peaks. This is the right tool for "has
this machine changed?". Baselines live on the host (`list_baselines`).

### Wait for something: `watch` + `wait_for_alert`

A watch is a rule **the device checks by itself**, 50 times a second, even when nothing is
polling it. Use watches instead of calling `read_sensors` in a loop.

| metric | unit | typical rule |
|---|---|---|
| `level_db` | dBFS (RMS) | above −30: loud. **below** −60 with `for_ms=5000`: it went quiet (machine stopped) |
| `peak_db` | dBFS (peak) | above −15: a bang, a knock, a clap |
| `motion_g` | g, gravity removed | above 0.05: it is being moved or is running |
| `accel_g` | g, total | below 0.3: free fall. above 2: an impact |
| `tilt_deg` | ° from the pose when armed | above 45: knocked over, a door or lid opened |
| `rotation_dps` | °/s | above 90: turned or spun |

```
watch(metric="peak_db", threshold=-15, name="knock", capture_ms=1000, pretrigger_ms=500)
wait_for_alert(wait_s=300)        # returns the trigger, with the capture's analysis
```

- `for_ms`: the condition must hold this long; `holdoff_ms`: minimum gap between triggers;
  `repeat=False`: fire once.
- On trigger the device can show a banner (`show_alert`, default on), beep (`beep_hz`) and
  capture up to 3 s (including pretrigger) of any sensor (`capture_sensor`).
- `list_watches` shows each rule's live value: use it to choose thresholds. Watches live in
  device RAM and are lost on restart.
- `tilt_deg` measures from the orientation at arming time; after moving the device on
  purpose, call `remove_watch(rebase=True)`.

Full reference: [docs/watches.md](docs/watches.md).

### Involve the person: `output`, `button_events`, `screenshot`

- `output(text="Done", style="ok")` shows a banner on the device screen (`info`, `ok`,
  `warn`, `error`). `output(beep_hz=1000, beep_ms=150)` beeps. `output(view="spectrum")`
  switches the screen. `output(screen="off")` darkens it.
- `button_events(wait_s=60, button="A")`: ask the user to press A, then wait. This is a
  physical confirmation ("press A when the machine is running"). Presses queue while you
  work.
- `screenshot()` returns an **image of the device screen** (even with the backlight off).
  Use it to check what the person at the device sees, or to show the user.

### Look after the device

`device_status` (uptime, dropped samples, link health, last capture), `battery_status`,
`configure` (mic rate/gain, IMU ranges, name, screen brightness/timeout, idle CPU clock),
`power` (off with wake on button, timer or motion; restart), `selftest`.

---

## 4. Screen views

| Level | Spectrum |
|---|---|
| ![level view](docs/img/screen-level.png) | ![spectrum view](docs/img/screen-spectrum.png) |
| **Motion** | **Vibration** |
| ![motion view](docs/img/screen-motion.png) | ![vibration view](docs/img/screen-vibration.png) |

- **level**: sound level −80…0 dBFS with peak hold.
- **spectrum**: live sound spectrum and its dominant frequency.
- **motion**: tilt ball, X/Y/Z acceleration bars, total g, tilt, gyro.
- **vibration**: live 0–800 Hz vibration spectrum, peak frequency, velocity RMS.

The header shows a pill per link (USB, BLE), lit when a host is talking. The band below the
view shows LISTENING / CAPTURE, your banners and watch alerts. The footer shows the battery.
The front button A cycles views; `get_capabilities().outputs.views` lists the ones the board has.

---

## 5. Recipes

**"Is the machine running?"** Take a baseline once while it runs. Later, `capture(2000)`
(sound) or `capture(2000, sensor="imu")` (vibration), and compare `rms_dbfs` /
`velocity_rms_mm_s` with the baseline, or call `compare_to_baseline`.

**"What frequency is that?"** `capture(2000, outputs=["peaks"], top_k=5)`. A motor at
1800 rpm shows 30 Hz (vibration); a fan blade pass shows blades × rev/s. For mains hum,
expect 50/60 Hz and harmonics.

**"Tell me when it stops."** `watch(metric="level_db", threshold=-60, direction="below",
for_ms=5000, name="stopped")`, then `wait_for_alert`. Pick the threshold between the
running and quiet levels you measured.

**"Tell me if someone opens it."** Attach the device to the lid or door, keep it still, then
`watch(metric="tilt_deg", threshold=20, name="opened", repeat=False)`. Use `motion_g` for
things that slide rather than tilt.

**"Record the bang."** `watch(metric="peak_db", threshold=-15, capture_ms=1500,
pretrigger_ms=500)`. The alert carries the analysis; `get_raw()` afterwards saves the audio.

**"Ask the person."** `output(text="Press A when ready", text_ms=0)`, then
`button_events(wait_s=120, button="A")`, then `output(text="")`.

**"Show me the device."** `screenshot()`.

**Several nodes.** `connect()` opens all of them; address each one with `device=`. Give
them names with `configure(name="garage")` so the names survive reconnects.

---

## 6. Reporting results honestly

- Quote the numbers with their units and the settings (rate, duration). The results carry them.
- Mention `dropped` samples or `raw_complete=false` when present.
- Sound levels are relative (dBFS), not calibrated SPL. Don't call −30 dBFS "30 dB".
- A single capture is a snapshot; for "is it normal" use a baseline.
- If a sensor isn't in `get_capabilities`, say so; don't call it.

---

## 7. Without MCP

**CLI** (bench use, same features):

```sh
cd host && uv sync
uv run sensorium list                         # USB ports and BLE nodes
uv run sensorium status                       # USB (first node found)
uv run sensorium --ble status                 # Bluetooth
uv run sensorium --port /dev/cu.usbmodem1101 capture --ms 2000
uv run sensorium read imu mic
uv run sensorium raw --ms 1000                # WAV file
uv run sensorium text "hello" --style ok
uv run sensorium view vibration
uv run sensorium screenshot shot.png
```

**Python:**

```python
from sensorium.client import DeviceClient
from sensorium.transport import open_transport

with DeviceClient(open_transport("ble", "sensorium-B1AD")) as dev:   # or ("serial", "/dev/cu.usbmodem1101")
    r = dev.capture(2000, outputs=["stats", "peaks"])
    print(r["stats"]["rms_dbfs"], r["peaks"])
    samples, meta = dev.fetch()             # raw int16 of the last capture
    print(dev.request("read", sensors=["imu"]))
```

**The wire protocol** (any language): JSON requests `{"cmd": "...", ...}` in binary frames
`[A5 5A][ver][type][seq u16][len u16][payload][crc16]`, or, for debugging, one JSON object
per line over USB serial (`python tools/jsonline.py PORT '{"cmd":"hello"}'`). Over
Bluetooth, write to characteristic `6e400002-b5a3-f393-e0a9-e50e24dcca9e` and subscribe to
notifications on `6e400003-…` (a Nordic-UART-style service, `6e400001-…`). Commands and
events are listed in the [README](README.md#device-commands).

---

## Working on this repository

- Firmware: `cd firmware && pio run -e m5sticks3 -e m5stickc_plus` (build both boards).
  Flash the StickS3 with `pio run -e m5sticks3 -t upload --upload-port <port>`.
- Host: `cd host && uv run pytest`.
- Bluetooth end-to-end check: `uv --directory host run python ../tools/ble_check.py` (on
  macOS, from an app with Bluetooth permission, such as Terminal.app).
- Layout and rules: [README](README.md#repository-layout). Only `firmware/src/boards/<board>/`
  knows pins and parts; application code uses the `hal/` and driver interfaces.
- When you add a tool or command, update its docstring (the MCP server's tool descriptions are
  what agents see), this file, and the README tables.
