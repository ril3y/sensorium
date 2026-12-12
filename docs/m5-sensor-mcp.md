# M5 Sensor MCP — Project Plan

A generic, wireless sensor node plus an MCP server that lets any agent or harness ask for acceleration, gyro, audio and battery data, raw or pre-processed. Inspired by Sinnes.ai's Vibration Sense, but **not tied to any one machine or use case**. Application logic (laser focus, stall detection, bite detection) lives in the client, never in the firmware.

---

## 0. Status (2026-12-08, firmware 0.3.0)

| Milestone | State |
|---|---|
| 1. Bring-up (Board A) | Done. Board A is a StickC Plus **SE**: no IMU fitted (I2C shows only 0x34, 0x51). AXP192 and SPM1423 mic work. |
| 2. Acquisition core | Done for audio: I2S PDM + DMA on core 1, sample ring with timestamps and drop counter. IMU polling waits for a board with an IMU. |
| 3. Protocol over serial | Done: framing + CRC, hello/status/configure/capture/analyze/fetch/mark/output/selftest, JSON-line debug mode. 750000 baud. |
| 4. DSP | Done: stats, Welch spectrum, peaks, bands, computed **while capturing** (streaming), so captures run up to 60 s in ~33 KB. |
| 5. BLE transport | Done: NimBLE, Nordic-UART-style service, no pairing; serial and BLE at once. ~56 ms/command, raw ~11.6 KiB/s on a Mac. Board A's ESP32 has no 2M PHY. |
| 6. MCP server | Done: Python (mcp 2.3, bleak, pyserial); tools in README. Not yet: start/stop capture, streaming. |
| 7. Board B | Waiting for hardware. HAL slot, optional-hardware hooks and PSRAM-sized raw buffer are ready. |
| 8. Example clients | Not started. |

Additions beyond the plan: a live status screen (level meter / spectrum view, link activity,
host text banner, battery) and a front-button view switch.

Design changes from the plan:
- Captures no longer go through a whole-capture RAM buffer. Analysis streams from the ring;
  raw audio is kept only up to the leftover RAM (~1.5 s at 16 kHz on Board A) for `fetch`.
  Needed because BLE costs ~50 KB of the 320 KB on a no-PSRAM ESP32.
- The ULP coprocessor was considered for DSP and rejected: on the ESP32 it has no multiply,
  8 KB of memory and no I2S access. It stays reserved for low-power wake (section 9).
- macOS: the app hosting the BLE client needs Bluetooth permission (see README).

---

## 1. Goals

- **Generic.** Firmware knows about sensors, captures and math, not about lasers, steppers or fishing rods.
- **Two transports, one protocol.** BLE (primary, cable-free) and USB serial (bench and fallback) carry the same commands and data.
- **Selective data.** The client chooses which sources are on and what comes back: raw samples, FFT, or summary stats.
- **Agent-friendly.** The MCP server returns compact, meaningful results by default (spectra, RMS, band energy, peaks), with raw data available on request.
- **Multi-board.** A hardware abstraction layer (HAL) so the same protocol and MCP run on the current stick and the next board.

## 2. Non-goals

- No application-specific logic on the device (no "focus mode", no "stall detector").
- No Wi-Fi dependency. Wi-Fi may be added later as a third transport.
- No hard real-time sync to external motion controllers. A BLE start command with pre-trigger padding is good enough.

---

## 3. Target hardware

### 3.1 Board A — M5StickC Plus (in hand, v1 target)

| Item | Detail |
|---|---|
| SoC | ESP32-PICO-D4, dual core, 240 MHz |
| RAM | 520 KB SRAM, **no PSRAM** |
| Power | AXP192 PMIC, ~120 mAh LiPo |
| IMU | MPU6886, I2C on G21 (SDA) / G22 (SCL), addr 0x68 |
| Mic | SPM1423 PDM MEMS mic (I2S PDM) |
| RTC | BM8563, addr 0x51 |
| PMIC addr | AXP192 at 0x34 |
| Other | 1.14" ST7789 LCD, IR LED, red LED, buzzer, buttons A/B, Grove port |

**Open items for Board A:**
- [x] Confirm the IMU is populated → **not populated** (Plus SE variant); 0x68 absent. (Original check: I2C scan on G21/G22 should show 0x34, 0x51 and 0x68; read register `0x75` (WHO_AM_I) to confirm the chip.)
- [ ] (moot on the SE: no IMU) Confirm whether the IMU INT pin is routed to a GPIO on this revision. If it is, wake-on-motion works without rework. If not, wake-on-motion needs a bodge wire (see §9).
- [x] Mic CLK G0 / DATA G34 (verified by captures and tone tests), buttons G37/G39, LCD SPI G15/G13/G5/G23/G18. IR LED G9 unverified.
- [ ] Verify the IR LED (G9) against the StickC Plus schematic (the Plus2 pinout differs).

**Board A constraints:**
- No PSRAM, so long buffered captures are out. Favour streaming and short captures into SRAM (tens of KB).
- Small battery. Treat it as a USB-powered bench tool for most work.
- Plus side: the AXP192 gives real battery telemetry (voltage, charge/discharge current, charge state, temperature).

### 3.2 Board B — next board (on order)

Slot reserved in the HAL. Fill in when it arrives: SoC, PSRAM, IMU part and INT wiring, mic interface, battery and power-management chip.

Expected wins over Board A: PSRAM for long buffered captures, larger battery, a better IMU, and a wired IMU interrupt for wake-on-motion.

---

## 4. Architecture

```
 ┌────────────── Device (ESP32) ──────────────┐        ┌──── Host ────┐
 │                                            │        │              │
 │  Core 1: acquisition + DSP                 │  BLE   │  Transport   │
 │   IMU FIFO poll (I2C burst reads)          │◄──────►│  layer       │
 │   Mic via I2S PDM + DMA                    │  USB   │  (BLE/serial)│
 │   FFT / RMS / band energy (esp-dsp)        │ serial │      │       │
 │   Ring buffers                             │        │  MCP server  │
 │                                            │        │      │       │
 │  Core 0: radio + protocol                  │        │  Agent /     │
 │   BLE stack, USB CDC, command parser       │        │  harness     │
 │   Status, battery, UI (LCD/buttons)        │        └──────────────┘
 │                                            │
 │  HAL: board_a.c / board_b.c                │
 └────────────────────────────────────────────┘
```

- **Core split.** The radio and protocol run on core 0 and acquisition and DSP on core 1, so BLE activity never causes dropped samples.
- **HAL.** One file per board covering pins, sensor drivers, the power chip, buffer sizes and capabilities. The firmware reports its capabilities to the host at connect.

---

## 5. Sensors and acquisition

### 5.1 IMU (MPU6886 on Board A)

- Polled FIFO, burst reads over I2C. Do not read one sample at a time.
- Sample rate: default 1 kHz; up to ~4 kHz accel-only with the DLPF bypassed (higher noise, ~2 kHz usable bandwidth).
- Turn the gyro off when only vibration is needed, to free bus time and FIFO space.
- Configurable full-scale range (±2/4/8/16 g; gyro ±250–2000 dps).
- I2C is shared with the RTC and PMIC, so keep other traffic off the bus during captures.
- Data rates: accel-only at 1 kHz ≈ 6 KB/s; accel + gyro at 1 kHz ≈ 12 KB/s; accel-only at 4 kHz ≈ 24 KB/s.

### 5.2 Microphone

- PDM mic via I2S with DMA, so it costs the CPU almost nothing.
- Covers frequencies well above the IMU's range. Pressed against a surface, it works as a contact mic.
- Raw audio (~32 KB/s at 16 kHz/16-bit) is too heavy to stream continuously alongside the IMU over BLE, so default to on-device FFT or band energy.

### 5.3 Battery and power

- Board A: AXP192 reports battery voltage, current, charge state and temperature.
- Board B: TBD in the HAL.

### 5.4 Extras (low priority)

LCD for status and results, buttons as event markers, buzzer for audible cues, and the IR LED as a generic output.

---

## 6. On-device processing (optional, client-selected)

All processing is generic and opt-in:

| Output | Description |
|---|---|
| `raw` | Timestamped samples |
| `fft` | Magnitude spectrum, N-point window (default 1024), configurable bin count and decimation |
| `stats` | RMS, peak, crest factor per axis or channel |
| `band_energy` | Energy in client-defined frequency bands |
| `peaks` | Top-K spectral peaks (frequency, magnitude) |

Use ESP-DSP for the FFTs; a 1024-point FFT takes a few milliseconds on the ESP32.

---

## 7. Device protocol (shared by BLE and serial)

Versioned from day one. Binary framing, with an optional JSON debug mode on serial.

**Frame:** `[magic][version][msg_type][seq][len][payload][crc16]`

### 7.1 Commands

| Command | Purpose |
|---|---|
| `HELLO` / `GET_CAPS` | Protocol version, board ID, firmware version, available sensors, rate limits, buffer size |
| `CONFIGURE` | Per source: enable, sample rate, range, output mode (`raw`/`fft`/`stats`/`band_energy`/`peaks`), FFT size, bands |
| `CAPTURE_START` | Start a capture; optional duration and pre-trigger ms |
| `CAPTURE_STOP` | Stop an open-ended capture |
| `CAPTURE_FOR` | Capture N ms into the device buffer, then notify |
| `FETCH` | Pull a buffered capture in chunks (resumable by offset) |
| `STREAM_ON` / `STREAM_OFF` | Live streaming of the configured outputs |
| `STATUS` | Battery, temperature, buffer free, dropped-sample counter, uptime |
| `MARK` | Insert an event marker into the current capture |
| `OUTPUT` | Drive generic outputs (LCD text, buzzer, LED, IR) |
| `SLEEP` / `WAKE_CONFIG` | Power modes, wake-on-motion thresholds (where supported) |

### 7.2 Data integrity

- Every sample block carries a device timestamp (µs) and a sequence number.
- The device counts dropped samples and reports them in every block and in `STATUS`.
- Pre-trigger: the device keeps a short rolling buffer so a capture can include data from before the start command, which absorbs BLE latency.

### 7.3 BLE specifics

- Request the largest MTU the host supports and use 2M PHY where available.
- One characteristic for commands, one for notifications (data and events).
- Short captures and on-device FFT are the default on Board A to stay within BLE throughput.

### 7.4 Serial specifics

- USB CDC with the same binary frames; JSON lines mode for debugging.

---

## 8. MCP server (host)

Wraps the protocol as tools. Transport-agnostic: the client never knows whether BLE or serial is in use.

| Tool | Returns |
|---|---|
| `list_devices` | Discovered sticks (BLE and serial) |
| `connect` / `disconnect` | Session |
| `get_capabilities` | Board, sensors, limits |
| `configure` | Applies sensor and output config |
| `capture` | Runs a capture (duration, pre-trigger) and returns the requested outputs |
| `start_capture` / `stop_capture` | Open-ended capture control |
| `get_spectrum` | FFT for a capture or a live window |
| `get_stats` | RMS, peak, band energy |
| `get_raw` | Raw samples, saved to a file (CSV/NPY) with a path returned, not dumped inline |
| `save_baseline` / `compare_to_baseline` | Generic spectral/stat comparison against a named reference |
| `battery_status` | Voltage, %, charging, current (if available) |
| `device_status` | Buffer, drops, temperature, firmware version |
| `mark` | Event marker |
| `output` | Screen text, buzzer, LED |

Design rules:
- Default to compact results; large data goes to files.
- Every result includes the config used, sample rate and drop count, so results are reproducible.
- Baselines are stored on the host, keyed by name.

---

## 9. Power and wake-on-motion

- Board A: the ESP32 plus BLE draws several mA; expect hours, not days, on 120 mAh.
- Wake-on-motion options:
  1. **INT wired** (verify on Board A): MPU6886 wake-on-motion → INT → RTC-capable GPIO → ext0 deep-sleep wake.
  2. **No INT**: IMU in low-power wake-on-motion mode, ESP32 in light sleep, timer wake every ~0.5 s to poll the motion flag over I2C.
  3. **Bodge**: if INT is floating, tack magnet wire (40–50 AWG) to the INT pad (pin 12, 3×3 mm LGA) and route it to a spare RTC-capable GPIO or into the power-on path.
- The ULP coprocessor can't reach the G21/G22 I2C bus; use it only for low-power housekeeping where the board allows.

---

## 10. Example clients (outside the firmware)

These live in harnesses or agents and only use the generic tools:

- **Galvo laser focus finding.** Step Z, fire a fixed short pulse on fresh material, capture mic band energy, repeat, then fit a curve and take the peak (finer than the Z step).
- **Stepper stall detection.** Compare motion windows against a baseline; flag missing expected vibration or a stall buzz signature.
- **Fishing rod bite detection.** Data collection for a classifier (strike vs. baitfish vs. chop) before moving to a dedicated low-power board.

---

## 11. Milestones

1. **Bring-up (Board A).** I2C scan, WHO_AM_I, AXP192 battery read, mic capture to serial. Verify the IMU and INT wiring.
2. **Acquisition core.** FIFO polling on core 1, mic I2S DMA, ring buffers, timestamps, drop counter.
3. **Protocol over serial.** Framing, `HELLO`/`CONFIGURE`/`CAPTURE_*`/`FETCH`/`STATUS`, JSON debug mode.
4. **DSP.** FFT, stats, band energy, peaks.
5. **BLE transport.** Same protocol, MTU/PHY tuning, throughput testing.
6. **MCP server.** Tools from §8, file output for raw data, baselines.
7. **HAL for Board B.** Port once it ships; add PSRAM buffering and native wake-on-motion.
8. **Example clients.** Laser focus script first.

---

## 12. Open questions

- What is Board B exactly, and what are its IMU INT routing and PSRAM size?
- ~~Host stack for the MCP server~~ → Python: mcp 2.3, bleak, pyserial, numpy (uv).
- ~~Firmware framework~~ → PlatformIO + Arduino-ESP32 2.0.17, own HAL (no M5Unified), LovyanGFX, NimBLE-Arduino.
- ~~Default FFT size and band set~~ → fft_size 1024 (256-2048 allowed), default outputs stats+peaks+bands, bands 20-250-1k-4k-8k-16k Hz up to Nyquist.
