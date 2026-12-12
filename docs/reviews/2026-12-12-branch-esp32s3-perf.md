# Review request: branch `esp32s3-perf` (sign-off before merging to main)

Repository: /Volumes/External/projects/m5ai. Branch `esp32s3-perf` at commit fa9b6eb, one
commit on top of main (4a3d209, the initial import of the whole project).

Please review **all code on the branch**, not only the last commit. That's the firmware in
`firmware/src`, the host library and MCP server in `host/src/m5sensor`, `tools/`, and
`.github/workflows/ci.yml`. The goal is sign-off before merging into main. Priority order:

## 1. The new commit (`git diff main..esp32s3-perf`)

- `firmware/src/dsp/dsp.cpp`: `dsp::init`, `dsp::realFftPower`. Real FFT of n points via an
  esp-dsp complex FFT of n/2 points, `dsps_fft2r_fc32` + `dsps_bit_rev_fc32`, then the split
  step written by hand. Check:
  - the split math, including k = 0 and k = n/2;
  - the twiddle recurrence, re-seeded every 64 steps;
  - the alignment requirement;
  - that the table init (`dsps_fft2r_init_fc32(nullptr, maxN/2)`) covers every n used
    (UI 512, captures 256–2048, selftest 256–2048);
  - thread safety: the UI task on core 1 and the protocol task on core 0 both call it.

  On hardware, `selftest` compares the fast path with the portable one: max error about
  −125 dB relative to the peak, about 3× faster.
- `firmware/src/dsp/stream_analyzer.cpp`, `firmware/src/ui/status_screen.{h,cpp}`: callers
  switched to `realFftPower`. Check:
  - the scaling equivalence (old: `mag = |X|/wsum`, ×2 for interior bins, squared; new:
    `|X|²/wsum²`, ×4);
  - the aligned allocations and frees;
  - the removed `im_[i] = 0` writes.
- `firmware/src/app/cpu_governor.h` and its use in `main.cpp` and `commands.cpp`:
  `setCpuFrequencyMhz` is called from the protocol task while core 1 runs I2S acquisition
  and the screen (SPI). Look for anything that can glitch, or work that runs at 80 MHz when
  it shouldn't:
  - triggered captures in `pollWatches`;
  - IMU captures;
  - the vibration view;
  - BLE requests, where boost is triggered by `transport->available()`.

  Also check the `seconds_at_mhz` accounting.
- `firmware/src/app/commands.cpp`:
  - the chip sensor (`readChip`; `temperatureRead()` on the S3 starts and stops the sensor
    on each call);
  - `configure` `cpu.idle_mhz` (validated before applying, saved to NVS);
  - `status` `cpu` and `reset_reason`.
- `firmware/src/app/selftest.cpp`: the FFT check. It once tripped the task watchdog, since
  fixed.
- `firmware/src/boards/m5sticks3/board_m5sticks3.cpp`: beep amplitude 0.25 because of
  brownouts.
- `.github/workflows/ci.yml`, `tools/merge_firmware.py`: the CI matrix, caching, the merged
  image offsets (chip read from the bootloader header), and the release job. The merged
  StickS3 image was flashed and booted on hardware. CI hasn't run on GitHub yet (no remote).
- `host/src/m5sensor/mcp_server.py`: `configure(cpu_idle_mhz)`, `read_sensors` docs.

## 2. Everything else

Correctness bugs, races, resource leaks, protocol robustness and API inconsistencies across
the rest of the tree. You've already reviewed watches, the screen state machine, button
events, the USB transport and the BMI270 any-motion setup. Re-check those only where the
new commit touches them. Areas not reviewed yet:
- `firmware/src/capture/`, `firmware/src/acq/`, `firmware/src/core/sample_ring.*`;
- `firmware/src/proto/` (framing, session, BLE transport);
- `firmware/src/drivers/` other than the BMI270 any-motion code;
- `host/src/m5sensor/` (`client.py`, `protocol.py`, `ble.py`, `transport.py`, `storage.py`,
  `compare.py`, `cli.py`).

## Tested on hardware (StickS3, firmware 0.5.0)

- 10 s idle: about 7 s at 80 MHz, 0 dropped mic samples.
- Mic and IMU captures right after idle: 0 dropped, 0 FIFO overflows.
- Vibration view: stays at 240 MHz.
- 300 USB requests arriving at the idle clock: 0 failures, 0 CRC errors, 0 abandoned.
- 60 BLE requests at the idle clock: 0 failures. Full BLE check passes (connect 1.3 s,
  35 ms round trip, 40 KiB/s fetch).
- Watch regression passes: simultaneous rules, dwell, pre-trigger anchor, limits, ids.
- Brownout test: 0 of 24 long beeps reboot at amplitude 0.25 (5 of 28 at 0.5, also on main).
- `uv run pytest`: 9 passed. Both boards build. The StickC Plus hasn't been run on hardware.

Please reply with findings (file:line, concrete failure scenario) or an explicit sign-off.
