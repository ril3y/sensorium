# Watches: alerts the device raises by itself

A **watch** is a rule the device checks on its own, 50 times a second, whether or not a host
is polling:

> *"Tell me when the sound level goes above −30 dBFS for 200 ms, and record 2 s around it."*
> *"Tell me if it's knocked over."* · *"Tell me when the compressor goes quiet for 5 s."*

When a rule's condition holds, the watch **fires**:

1. The device sends a `trigger` event to every connected host. Nothing has to be polling;
   the host library queues the events until an agent asks for them.
2. Optionally, the device shows an `ALERT` banner (which also wakes the screen) and beeps.
3. Optionally, it runs a capture. For the mic this includes sound from *before* the
   trigger. The capture's analysis arrives as a `trigger_capture` event.

Each watch keeps a trigger count, the time and value of its last trigger, and its live
value, so an agent that connects later can see what happened.

## Quick examples (MCP)

```python
# A loud event, with 2 s of audio around it (0.5 s before, 1.5 s after)
watch(metric="peak_db", threshold=-20, name="bang",
      capture_ms=1500, pretrigger_ms=500, capture_outputs=["stats", "peaks"])

# Knocked over: more than 45° away from how it was sitting when armed
watch(metric="tilt_deg", threshold=45, name="tipped", beep_hz=1500, repeat=False)

# Machine stopped: sound level below -60 dBFS for 5 seconds
watch(metric="level_db", threshold=-60, direction="below", for_ms=5000, name="stopped")

# Dropped: total acceleration under 0.4 g (free fall)
watch(metric="accel_g", threshold=0.4, direction="below", window_ms=50, name="freefall")

# Vibration started: movement over 0.05 g, with a 1 s motion capture
watch(metric="motion_g", threshold=0.05, name="running", capture_ms=1000,
      capture_outputs=["stats", "peaks"])

wait_for_alert(wait_s=600)      # alerts so far, or wait for the next one
list_watches()                  # live values, counts, last trigger
remove_watch(watch_id=2)        # or remove_watch(all=True)
remove_watch(rebase=True)       # tilt watches: "where it is now" becomes the reference
```

The same rules from a script, through the host library:

```python
from sensorium.client import DeviceClient
from sensorium.transport import SerialTransport

c = DeviceClient(SerialTransport("/dev/cu.usbmodem211201")); c.open()
c.request("watch", action="add", metric="peak_db", threshold=-20, name="bang",
          capture={"duration_ms": 1500, "pretrigger_ms": 500, "outputs": ["stats", "peaks"]})
ev = c.wait_event(600, kind="trigger")
```

## Metrics

| metric | sensor | unit | what it measures over `window_ms` | default window |
|---|---|---|---|---|
| `level_db` | mic | dBFS | RMS sound level | 100 ms |
| `peak_db` | mic | dBFS | loudest sample; catches clicks and bangs | 50 ms |
| `motion_g` | imu | g | largest departure of acceleration from a slow (~1 s) baseline; gravity and orientation cancel out, leaving only movement | 200 ms |
| `accel_g` | imu | g | total acceleration including gravity (1 g at rest): the max with `above` (impact, ~2 g+), the min with `below` (free fall, under ~0.3 g) | 100 ms |
| `tilt_deg` | imu | ° | angle between the averaged gravity direction and the direction when the watch was armed | 200 ms |
| `rotation_dps` | imu | °/s | largest gyro rate (all axes combined) | 200 ms |

`get_capabilities` → `watch.metrics` lists the metrics this board supports. A board without
an IMU has only the mic metrics.

Rough scale for `motion_g`, from tests on a StickS3:
- a fan or motor on the same desk: 0.005–0.02 g
- picking the stick up: about 0.1 g
- a firm shake: 0.5 g and up

Watch `list_watches()` for a minute to see your own baseline before choosing a threshold.
`read_sensors(["mic"])` gives the current sound level.

## Parameters

| parameter | default | meaning |
|---|---|---|
| `metric`, `threshold` | (required) | what to measure, and the level at which to fire |
| `direction` | `above` | `above` fires when value > threshold; `below` when value < threshold |
| `window_ms` | per metric | how much recent data each check looks at (10–2500 ms) |
| `for_ms` | 0 | the condition must hold continuously this long before firing (0–600000) |
| `holdoff_ms` | 2000 | minimum time between two triggers of the same watch |
| `hysteresis` | per metric | after firing, the value must come back this far past the threshold before the watch can fire again (default 3 dB for sound, 5° for tilt, 0.05 g for `accel_g`, otherwise 20 % of the threshold) |
| `repeat` | true | false: fire once, then the watch disables itself (it stays listed) |
| `name` | — | up to 15 characters; shown in the banner and events |
| `show_alert` | true | show `ALERT <name>: <metric> <value>` on the screen for 5 s |
| `beep_hz` | 0 | beep this frequency for 150 ms when firing (skipped on mic watches that also capture, so the beep doesn't land in the recording) |
| `capture_ms`, `pretrigger_ms` | 0 | run a capture on trigger; `capture_ms + pretrigger_ms` ≤ 3000 |
| `capture_sensor` | the watched sensor | `mic` or `imu` (e.g. record sound when it's knocked) |
| `capture_outputs` | stats, peaks | which analyses to send back (as in `capture`) |
| `capture_rate`, `capture_channels` | — | IMU capture rate (25–1600 Hz) and channels (`accel`, `gyro`, `both`) |

**Firing**, step by step. Every 20 ms, each enabled watch:
1. computes its value over `window_ms`;
2. if the watch has already fired, waits until the value is back past `threshold ± hysteresis`
   before it re-arms (so a value hovering at the threshold fires once, not repeatedly);
3. starts a timer when the condition becomes true, and resets it the moment the condition is
   false;
4. fires when the timer passes `for_ms`, provided `holdoff_ms` has passed since the last
   trigger.

All watches are checked on the same moment, so two rules that cross together both fire.

**Pre-trigger.** A mic capture records the moment the watch fired, then reads back
`pretrigger_ms` from that sample. The capture's marker list contains `trigger:<name>` at
exactly `pretrigger_ms`. The longest pre-trigger depends on the audio history: 8 s on the
StickS3 at 16 kHz, 0.5 s on the StickC Plus. IMU captures have no pre-trigger, because
motion data isn't recorded continuously.

## Alerts

`wait_for_alert(wait_s, watch_id)` returns every queued alert, or waits up to `wait_s` for
the next one. Returned alerts are removed from the queue (256 events at most).

```json
{"alerts": [{
  "watch": 1, "name": "bang", "sensor": "mic", "metric": "peak_db", "unit": "dbfs",
  "value": -2.3, "threshold": -20, "direction": "above", "count": 1,
  "uptime_ms": 13881, "host_time": 1797109655.58,
  "capture_result": {
    "capture": {"id": 7, "duration_ms": 2000, "pretrigger_ms": 500,
                "markers": [{"label": "trigger:bang", "t_ms": 500}], "...": "..."},
    "stats": {"rms_dbfs": -4.1, "peak_dbfs": 0.4, "...": "..."},
    "peaks": [{"hz": 2000, "dbfs": -5.4}, "..."]}}],
 "timed_out": false}
```

- `count` is the watch's trigger number. `uptime_ms` is the device clock at the trigger;
  `host_time` is when the event arrived (unix seconds).
- `dropped_triggers` appears if the device's queue of 8 pending triggers overflowed.
- `capture_error` replaces `capture_result` if the triggered capture failed.
- A result too large for one event (a long spectrum) comes back as just the capture
  description, with a note. `get_spectrum` / `get_stats` re-analyse the device's *latest*
  capture; check that `device_status` still shows the same capture id before using them.

`list_watches()` shows each rule as configured, plus:
- `value`: the live value at the last check;
- `armed`: false while it waits for the value to come back past the hysteresis band;
- `count`, `last_trigger_ms_ago`, `last_trigger_value`.

## Limits and behaviour

- **4 watches** per device (`watch.max`). IDs are 1–255 and never repeat among live watches.
- **Watches live in RAM.** They are lost on restart or power-off. To wake a powered-off
  device on movement, use `power(action="off", wake=["motion"], motion_g=...)`, which uses the
  IMU's own motion detector.
- **Requests wait during a triggered capture**, up to 3 s. That limit keeps it under the
  host's 5 s request timeout.
- **Pauses.** While the device is busy (a host `capture`, a triggered capture, a long beep),
  watches aren't checked. A pause over 200 ms resets `for_ms` timers, and IMU watches restart
  their motion history, so a pause never counts as the condition holding.
- **The tilt reference** is taken on the first check after arming, once a full window of
  samples exists. Arming a watch on an otherwise idle IMU starts fresh history, so nothing
  from before the watch counts.
- **Sound windows** can't be longer than the audio history (checked when the watch is added).
- IMU watches read the IMU 100 times a second over I²C. They keep working while the screen's
  Vibration view streams. They pause during a host capture, like all watches.

## Device protocol

One command, `watch`, with an `action`:

| action | params | returns |
|---|---|---|
| `add` | `metric`, `threshold`, `direction`, `window_ms`, `for_ms`, `holdoff_ms`, `hysteresis`, `repeat`, `name`, `alert: {show, beep_hz}`, `capture: {<capture params>}` | `watch` (as listed) |
| `list` | | `watches: [...]` |
| `remove` | `id` | `removed` |
| `clear` | | `cleared` |
| `rebase` | | `rebased`: tilt watches re-take their reference |

Events (sent unsolicited on every framed, connected link):

```json
{"event": "trigger", "watch": 1, "name": "bang", "sensor": "mic", "metric": "peak_db",
 "unit": "dbfs", "value": -2.3, "threshold": -20, "direction": "above", "count": 1,
 "uptime_ms": 13881, "capture": true, "capture_ms": 2000}
{"event": "trigger_capture", "watch": 1, "name": "bang", "trigger": 1, "result": {...}}
```

`trigger_capture.trigger` equals the `count` of the trigger it belongs to. On failure, it has
`error` instead of `result`; if the result was too large, it has `truncated` and `capture`.

Code: `firmware/src/app/watches.cpp` (rules, evaluation, events) and
`host/src/sensorium/mcp_server.py` (`watch`, `list_watches`, `remove_watch`, `wait_for_alert`).
