# Sensorium: real-world sensing for AI agents

**Give an agent ears and a sense of touch.** A small wireless sensor node clips onto a machine,
a desk or a rod and measures the physical world: sound, vibration, motion and tilt, buttons
and battery. An MCP server turns it into tools any agent can call: *"capture 2 seconds and
tell me the dominant frequency"*, *"compare this motor to yesterday's baseline"*, *"tell me
if it gets knocked over"*, *"beep and show 'done'"*.

![The status screen, spectrum view](docs/img/screen-spectrum.png)

**Agents:** read [AGENTS.md](AGENTS.md). It explains how to connect over USB or Bluetooth, what
each sensor and tool does, and recipes for common jobs.

The device only measures; it knows nothing about lasers, motors or fishing rods. The
application logic lives in the agent or script that calls the tools.

- **On-device analysis:** RMS, peak, crest factor, Welch spectrum, top peaks and band energy,
  computed while the capture runs, so a 60 s capture needs about 33 KB of RAM.
- **Raw audio on request:** written to WAV, NPY or CSV files on the host, never dumped into
  the agent's context.
- **Two links, one protocol:** USB serial or BLE (no pairing). Every command and tool works
  the same on both, and both can be connected at once.
- **Vibration analysis:** IMU captures at up to 1600 Hz per axis with spectra, peaks, band
  RMS and ISO 10816 velocity RMS (mm/s).
- **Watches (alerts):** rules the device checks by itself ("sound above −30 dBFS",
  "moved", "tilted 45°", "free fall", "went quiet for 5 s"). A watch can beep, show a
  banner and capture the moment, including sound from before it. See
  [docs/watches.md](docs/watches.md).
- **Pre-trigger:** mic captures can include sound from *before* the request (8 s on the
  StickS3), which absorbs link delay when you time a capture against something you just did.
- **Baselines:** save a named reference and compare later captures to it (band deltas, new
  and missing peaks, spectrum correlation).
- **Live status screen:** sound level, sound spectrum, motion (tilt ball) and vibration
  views, link activity, battery, and text messages from the agent. Brightness and an idle
  timeout save battery; any button wakes it.
- **Buttons and power:** button presses reach the agent as events. The agent can power the
  device off and have it wake on a button, a timer or motion.
- **Multi-board:** a hardware layer keeps all wiring in one folder per board.

## Status

Firmware 0.5.1, host 0.4.0, protocol 1. Two boards:

| | board | env | chip | sensors | notes |
|---|---|---|---|---|---|
| <a href="https://shop.m5stack.com/products/m5sticks3-esp32s3-mini-iot-dev-kit"><img src="https://cdn.shopify.com/s/files/1/0056/7689/2250/files/1_f50b328d-f753-4bef-92ec-6f0e8a69e5c0.webp?v=1769049123&width=240" width="120" alt="M5StickS3"></a> | **[M5StickS3](https://shop.m5stack.com/products/m5sticks3-esp32s3-mini-iot-dev-kit)** (primary)<br>[docs](https://docs.m5stack.com/en/core/StickS3) | `m5sticks3` | ESP32-S3, 8 MB PSRAM | ES8311 mic + speaker, BMI270 IMU, M5PM1 power chip, buttons A, B, power | USB-Serial/JTAG link, power-off with timer/motion wake |
| <a href="https://shop.m5stack.com/products/m5stickc-plus-se-mini-iot-dev-kit-esp32-pico"><img src="https://cdn.shopify.com/s/files/1/0056/7689/2250/files/M5StickC_PLUS_SE_Mini_IoT_Dev_Kit_ESP32-PICO2.webp?v=1784258111&width=240" width="120" alt="M5StickC Plus SE"></a> | [M5StickC Plus SE](https://shop.m5stack.com/products/m5stickc-plus-se-mini-iot-dev-kit-esp32-pico)<br>[docs](https://docs.m5stack.com/en/core/StickC-Plus_SE) | `m5stickc_plus` | ESP32-PICO-D4 | SPM1423 PDM mic, buzzer, AXP192 | the SE variant has no IMU |

Product photos: M5Stack.

Plan, design decisions and milestone history: [docs/project-plan.md](docs/project-plan.md).

## The screen

| Level meter | Live spectrum |
|---|---|
| ![level view](docs/img/screen-level.png) | ![spectrum view](docs/img/screen-spectrum.png) |
| **Motion** | **Vibration** |
| ![motion view](docs/img/screen-motion.png) | ![vibration view](docs/img/screen-vibration.png) |
| **Message from the agent** | |
| ![text banner](docs/img/screen-alert.png) | |

These are real screenshots, taken from the device with the `screenshot` tool.

- **Header:** firmware version and one pill per link (USB, BLE). It flashes white on every
  request, stays green while requests keep coming, and turns blue when a BLE host is connected
  but quiet.
- **Views:** the front **A button** cycles through them, or the agent picks one
  (`output view="motion"`). Only views the board's sensors support are offered.
  - **Level:** mic level from −80 to 0 dB with a peak-hold tick.
  - **Spectrum:** live mic spectrum on a log frequency axis, with the dominant frequency.
  - **Motion:** a tilt ball that rolls downhill, X/Y/Z acceleration bars (±2 g), total g,
    tilt angle and gyro rates.
  - **Vibration:** live 0–800 Hz acceleration spectrum (1600 Hz IMU stream), the peak
    frequency, velocity RMS in mm/s and RMS g. It hands the IMU over at once when a host
    starts an IMU capture.
- **Status band:** LISTENING / CAPTURE, a banner sent by the agent
  (`output text="Done" style="ok"`), or a watch's ALERT. At boot it shows the BLE name.
- **Footer:** battery voltage, %, charging state, uptime and a heartbeat dot.
- **Screen power:** `output screen="off"` darkens it now. `configure screen_timeout_s=N`
  turns it off after N idle seconds, and `screen_brightness` sets the level; both are saved
  on the device. Any button press wakes it without changing the view, and so does a message
  or a view change from the agent.

## Quick start

You need [PlatformIO](https://platformio.org/) and [uv](https://docs.astral.sh/uv/).

**1. Flash the firmware**

```sh
cd firmware
cp local.ini.example local.ini      # set upload_port / monitor_port to your stick
pio run -e m5sticks3 -t upload      # or -e m5stickc_plus
```

**2. Talk to it from the bench CLI**

```sh
cd host && uv sync
uv run sensorium list                       # USB ports and BLE nodes in range
uv run sensorium status                     # over USB
uv run sensorium --ble status               # over BLE
uv run sensorium capture --ms 2000          # on-device stats, peaks, bands
uv run sensorium raw --ms 1000              # raw audio to a WAV file
uv run sensorium text "hello" --style ok    # banner on the screen
uv run sensorium view spectrum
uv run sensorium screenshot shot.png        # what the screen shows, as PNG
```

**3. Add the MCP server to Claude Code**

```sh
claude mcp add sensorium -- uv --directory /path/to/sensorium/host run sensorium-mcp
```

[AGENTS.md](AGENTS.md) is the guide for the agent (connecting, tools, sensor modes, recipes).
Then ask things like:

> Connect to the sensor, capture 3 seconds and tell me the loudest frequencies.
>
> Save a baseline called "fan-normal". … Now compare to "fan-normal": did anything change?
>
> Switch the sensor screen to the spectrum view and show "measuring" on it.
>
> Capture 2 seconds of vibration from the IMU. What's the dominant frequency and the velocity RMS?
>
> Watch for a loud bang, record it, and tell me when it happens.
>
> Ask me to press button A, and wait for it.
>
> Take a screenshot of the sensor's screen.

## MCP tools

| Tool | Does |
|---|---|
| `list_devices` | USB ports plus a BLE scan; each entry has a transport and address |
| `connect` / `disconnect` | open a link (auto, serial or BLE); returns the capabilities |
| `get_capabilities` | board, sensors, outputs, power, watch metrics, limits |
| `device_status` / `battery_status` | uptime, heap, dropped samples, power, screen, last capture, link health |
| `read_sensors` | instant readings: accel/gyro/tilt and IMU temperature, battery and USB voltage, buttons, sound level, chip (die temperature on the S3, CPU clock, free memory) |
| `configure` | mic rate and gain, IMU ranges, device name, screen brightness and idle timeout, idle CPU clock |
| `capture` | mic or IMU capture plus on-device analysis; `save_raw` also writes a file |
| `get_spectrum` / `get_stats` | re-analyse the last capture, or take a new one |
| `get_raw` | raw samples of the last capture to WAV/NPY/CSV, with a .json sidecar |
| `save_baseline` / `compare_to_baseline` / `list_baselines` | named references stored on the host |
| `mark` | drop an event marker into the live stream |
| `output` | LED, beep, screen text banner, screen view, screen on/off |
| `screenshot` | image of what the device screen shows (boards with PSRAM), optionally saved as PNG |
| `button_events` | button presses since the last call, or wait for the next one |
| `watch` / `list_watches` / `remove_watch` / `wait_for_alert` | device-side alerts ([docs/watches.md](docs/watches.md)) |
| `power` | power off (wake on button, timer or motion, with adjustable sensitivity) or restart |
| `selftest` | hardware check (I2C scan, each sensor's presence) |

Every result carries the configuration, sample rate and dropped-sample count it was made
with, so results are reproducible. Files go to `$SENSORIUM_DATA_DIR` or `~/.sensorium`.

**Limits.** `get_capabilities` reports the live values.
- **Captures:** up to 60 s on both boards.
- **StickS3:** raw audio up to ~131 s at 16 kHz (PSRAM), pre-trigger up to 8 s, IMU capture
  at 25–1600 Hz.
- **StickC Plus:** raw audio for the first ~1.5 s, pre-trigger up to 480 ms.
- **FFT sizes:** 256–2048.

## How it works

```
 ┌──────────────── Device (ESP32) ────────────────┐         ┌──────── Host ────────┐
 │ core 1: mic (I2S PDM + DMA) ─► sample ring     │         │                      │
 │                                   │            │  USB    │ Transport (serial,   │
 │ core 0: protocol task ◄───────────┘            │◄───────►│  BLE)                │
 │   capture: ring ─► streaming analysis          │  BLE    │ DeviceClient         │
 │            └─► raw buffer (first ~1.5 s)       │         │ MCP server / CLI     │
 │   one Session per link, one command handler    │         │ files, baselines     │
 │   BLE stack (NimBLE)   status screen task      │         │                      │
 │ HAL: boards/<board>/ owns all wiring           │         └──────────────────────┘
 └────────────────────────────────────────────────┘
```

- **Cores.** Core 1 runs mic acquisition (top priority) and the screen; core 0 runs the
  protocol task (requests, captures, analysis, watches), the button scanner and Bluetooth.
  Radio traffic never drops samples, and drawing never delays a request. Every block is
  timestamped and dropped samples are counted.
- **FFT.** Spectra use Espressif's esp-dsp FFT (SIMD on the ESP32-S3, assembly on the
  ESP32) through a real-input wrapper, about 3× faster than the portable C version, which
  stays as the fallback. `selftest` checks the two against each other and reports both
  timings: on the StickS3, 553 µs vs 1575 µs at 1024 points, agreeing to −125 dB.
- **CPU clock.** The prebuilt Arduino core has no automatic frequency scaling, so the
  firmware switches the clock itself: 240 MHz the moment a request arrives, a capture runs
  or the vibration view streams, and the idle clock after 3 quiet seconds. The idle clock is
  80 MHz on the StickS3 by default (`configure cpu.idle_mhz` = 80, 160 or 240; 240 turns
  scaling off). The StickC Plus defaults to 240 until it's tested. `status` shows
  `cpu.seconds_at_mhz`, and `reset_reason` (panic, task_watchdog, brownout, …) says why
  the chip last restarted.
- **Captures** read the sample ring by index (which is how pre-trigger works) and feed a
  streaming analyser, so their length is limited by time, not RAM.
- **Frames:** `[A5 5A][ver][type][seq u16][len u16][payload][crc16]` (CRC-16/CCITT-FALSE).
  Requests and responses are JSON payloads; raw samples come back in binary DATA frames
  (`[capture_id u32][offset u32][s16le...]`), re-requested by offset if one is lost.
  For debugging, the same JSON can be typed as a plain line over serial.
- **BLE:** advertises as `sensorium-XXXX` with a Nordic-UART-style service (write requests to
  `6e400002-…`, responses as notifications on `6e400003-…`), so generic BLE UART apps can
  send JSON lines. Measured on a Mac: ~56 ms per command, raw download ~11.6 KiB/s
  (USB at 750000 baud: ~75 KiB/s).

### Device commands

| cmd | params | returns |
|---|---|---|
| `hello` / `get_caps` | | proto, fw, board, sensors, outputs, links, limits |
| `status` | | uptime, heap, link, CRC errors, cpu (clock, time at each clock), reset_reason, mic (rate, dropped), power, screen, last capture |
| `configure` | `mic: {rate, gain_db}`, `imu: {accel_range_g, gyro_range_dps}`, `device: {name}`, `screen: {brightness, timeout_s}`, `cpu: {idle_mhz}` | applied config |
| `capture` | `sensor` mic/imu, `duration_ms` (≤60000), `pretrigger_ms` (mic), `rate`/`channels` (imu), `outputs` [stats, spectrum, peaks, bands], `fft_size`, `bins`, `agg` max/mean, `top_k`, `min_hz`, `bands` [[lo, hi], …] | capture metadata, config, requested outputs |
| `analyze` | same output params | outputs for the last capture (any settings if its raw audio is complete, else the same fft_size) |
| `fetch` | `offset`, `count`, `chunk` | header, then DATA frames (binary mode only) |
| `mark` | `label` | sample index and time of the marker |
| `screenshot` | | header (`width`, `height`, `format` rgb565be), then DATA frames `[id u32][first row u32][pixels]` (binary mode only) |
| `output` | `led`, `beep: {hz, ms}`, `text`, `text_ms`, `style`, `view`, `screen` on/off | current view |
| `read` | `sensors` (imu, battery, buttons, mic, chip), `avg_ms`, `window_ms` | instant readings per sensor |
| `power` | `action` off/restart, `wake` [button, timer, motion], `seconds`, `motion_g`, `motion_ms` | accepted wake sources |
| `watch` | `action` add/list/remove/clear/rebase, rule params | see [docs/watches.md](docs/watches.md) |
| `selftest` | | I2C scan, each sensor's presence and identity |

The device also sends unsolicited **events** on every connected link: `button` (`button`,
`action` press/release/long, `held_ms`), `trigger` and `trigger_capture` (watches).

## Repository layout

```
firmware/                     PlatformIO, Arduino-ESP32
  platformio.ini              one [env] per board
  src/main.cpp                board-agnostic entry: tasks, links, buffer sizing
  src/hal/board.h             Board interface; optional display, buttons, buzzer, LED
  src/boards/<board>/         ALL wiring for one board (pins.h + board_*.cpp)
  src/drivers/                bus/, imu/, power/, mic/, display/ (interface + parts)
  src/core/sample_ring.*      sample ring addressed by absolute sample index
  src/acq/                    mic -> ring task (core 1)
  src/capture/                captures with pre-trigger and markers
  src/dsp/                    FFT, stats, Welch, peaks, bands; stream_analyzer.*
  src/proto/                  framing, Transport interface, serial + BLE, Session
  src/app/                    command set, watches, button events, UI interface, selftest
  src/ui/status_screen.*      the status screen
host/                         Python (uv): mcp 2.3, bleak, pyserial, numpy
  src/sensorium/               protocol, transport, ble, client, storage, compare,
                              mcp_server, cli
tools/                        jsonline.py (type commands by hand), ble_check.py,
                              merge_firmware.py (one flashable image per board)
.github/workflows/ci.yml      build every board, host tests, releases on v* tags
AGENTS.md                     how agents use the devices (CLAUDE.md includes it)
docs/project-plan.md          plan, design decisions, milestone status
docs/watches.md               device-side alerts: metrics, parameters, events
```

**Rules:** application, protocol, DSP and UI code include only `hal/` and the abstract driver
headers. Only `boards/<board>/` knows pins and concrete parts. Optional hardware is reported
by the board and skipped when absent. New links implement `Transport` on both sides and
nothing else changes.

## Adding a board

1. Create `src/boards/<name>/pins.h` and `board_<name>.cpp` implementing `Board` and `Board& board()`.
2. Put new parts in `src/drivers/<kind>/`, implementing the existing interface.
3. Add `[env:<name>]` to `platformio.ini` with `build_src_filter = ${env.build_src_filter} +<boards/<name>/>`.
4. Opt into optional hardware by overriding `display()`, `buttonCount()`/`buttonDown()`,
   `hasBuzzer()`/`beep()` and `hasStatusLed()`/`setStatusLed()`. BLE comes with any ESP32 that
   has Bluetooth; define `M5_DISABLE_BLE` to leave it out. Boards with PSRAM raise
   `captureBufferBytes` for longer raw audio.

## Notes and gotchas

- **Serial (StickC Plus) runs at 750000 baud.** 921600 does not work through its USB-serial
  chip on macOS. The StickS3 uses the ESP32-S3's built-in USB-Serial/JTAG port, driven
  directly rather than through Arduino's USB serial class, which lost bytes under load.
  Its baud rate setting is ignored.
- **StickS3 power button.** It goes through the power chip, which is polled every 50 ms.
  Long-press powers the board on; a double click powers it off.
- **Memory (Board A: 320 KB RAM, no PSRAM).** BLE takes ~50 KB, so the raw capture buffer is
  sized at boot from what is left, after keeping a reserve for the protocol task and the
  analysis. `status` reports `heap_free`, `heap_largest_block` and `capture_buffer_bytes`.
- **macOS Bluetooth permission.** The app the host runs under (your terminal, or the app hosting
  the MCP client) needs Bluetooth permission. An app without `NSBluetoothAlwaysUsageDescription`
  in its Info.plist gets the process killed; the host detects this and raises a clear
  `PermissionError` instead. Terminal.app and iTerm ask once; manage it in System Settings >
  Privacy & Security > Bluetooth.
- **Mic slot fix (firmware 0.3.1).** The ESP32's mono PDM mode alternates between two
  differently-offset sample streams, which put a false twin of every tone at (rate/2 − f)
  and a tone at rate/2. The driver now runs the mic in stereo and keeps one slot; twins are
  30–60 dB down. Data captured with 0.3.0 or earlier contains these twins.
- **Aliasing above rate/2.** The ESP32's built-in PDM filter lets some content above half the
  sample rate fold back into the band (a 10.6 kHz harmonic shows at 5.3 kHz at 16 kHz). Use
  48 kHz for sources with strong high harmonics.
- **The buzzer** is a square wave and puts most of its energy into harmonics (7–17 kHz), so
  its fundamental reads quiet. The analysis matches numpy to within 0.05 dB.

## Development

```sh
cd firmware && pio run -e m5sticks3 -e m5stickc_plus      # build every board
cd host && uv run pytest                              # host tests
uv --directory host run python ../tools/ble_check.py  # BLE end-to-end check
python tools/jsonline.py /dev/cu.usbserial-XXXX '{"cmd":"status"}'
```

**CI** (`.github/workflows/ci.yml`): every push and pull request builds the firmware for each
board in the matrix, posts the flash and RAM sizes in the run summary, keeps the images as
artifacts for 30 days, and runs the host tests. Pushing a tag `vX.Y.Z` also makes a GitHub
release with one merged image per board. To flash one without PlatformIO:

```sh
pip install esptool
esptool.py --chip auto write_flash 0x0 m5sticks3-factory.bin   # new board: everything
esptool.py --chip auto write_flash 0x10000 m5sticks3-app.bin   # update: keeps settings
```

The factory image covers the whole start of flash, including the settings area, so it
**erases saved settings** (device name, screen brightness and timeout, idle CPU clock). To
update a configured board, flash only the app image at 0x10000, as above.

When adding a board, add its env to the `matrix.env` list in the workflow. The platform and
libraries are pinned in `platformio.ini` to the versions the firmware is tested with.
