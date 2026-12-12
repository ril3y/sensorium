# Code review request: m5ai firmware + host (2026-12-12)

Project: `/Volumes/External/projects/m5ai`. A sensor node for AI agents.
- Firmware: C++ in `firmware/src`, PlatformIO, Arduino-ESP32 2.0.17 (ESP-IDF 4.4). Main
  board is the M5StickS3 (ESP32-S3). Build: `cd firmware && pio run -e m5sticks3`.
- Host: Python in `host/src/m5sensor` (uv). Tests: `cd host && uv run pytest -q`.
- Nothing is committed yet, so there is no diff; please read the files below directly.
- Please only read and report. Do not edit files, flash the device or run git commands.

## What to look for

Correctness bugs first: data loss, races between FreeRTOS tasks, wrong units or scaling,
buffer bounds, error paths that leave hardware in a bad state. Then anything that would
confuse a caller of the MCP tools. Skip style.

## Areas and files

1. USB link without data loss (replaces the Arduino USB CDC class, which dropped writes).
   - `firmware/src/proto/usb_jtag_transport.h`, `.cpp`: polls the USB-Serial/JTAG FIFOs.
   - `firmware/src/proto/session.cpp` (`writeAll`, `sendEvent`): gives up on a frame after
     2 s with no progress.
   - Measured: 3000 requests plus 14 bulk fetches (652,800 samples), 0 failures, 0 CRC errors.
2. IMU vibration capture (BMI270 FIFO at up to 1600 Hz).
   - `firmware/src/drivers/imu/bmi270.cpp` (`streamStart`, `streamRead`, `streamStop`).
   - `firmware/src/capture/capture_engine.cpp` (`captureFrames`).
   - `firmware/src/app/commands.cpp` (`captureImu`, `ImuSink::push`, `emitImuOutputs`,
     velocity RMS).
3. Sharing the IMU FIFO between a host capture and the on-device vibration screen.
   - `firmware/src/drivers/imu/imu_lease.h` (new): FreeRTOS mutex; the host always wins.
   - Users: `commands.cpp` (`captureImu`, `powerTask`), `firmware/src/ui/status_screen.cpp`
     (`vibStart`, `vibStop`, `updateVibration`).
4. New screens: `firmware/src/ui/status_screen.cpp` / `.h`: motion view (tilt ball, x/y/z
   bars) and vibration view (FFT of the 3 accel axes, peak, velocity RMS).
5. Button events to the host.
   - `firmware/src/app/button_events.h`, `.cpp` (new): debounce, press/release/long, and
     power button clicks via the M5PM1 power chip.
   - `firmware/src/main.cpp` (`protocolTask`): sends events on links with a host attached.
   - Host: `host/src/m5sensor/client.py` (`events`, `wait_event`), and the
     `button_events` tool in `host/src/m5sensor/mcp_server.py`.
6. Power chip: `firmware/src/drivers/power/m5pm1.cpp` (`read` had a 12-bit mask that turned
   4.9 V into 0.82 V; now removed) and `firmware/src/drivers/power/power.h` (unknown values
   are NAN and omitted).

## Reply

Send findings to mailbox `m5ai`, each with file:line, what goes wrong, and a concrete
case that triggers it. Say which ones you are unsure of.
