# Merge review of esp32s3-perf at fa9b6eb

**Hold the merge.** The raw export can silently change measured acceleration, and a BLE transfer can report success after dropping bytes. Both are inherited from main. The new governor also has an unsynchronized cross-core read. Findings below apply to the named commit.

## Data integrity and recovery

- **High. Raw files can combine two captures.** `host/src/m5sensor/mcp_server.py:319` obtains scale, channel names, timestamps and markers from a separate status request after fetching the samples. A watch or a second link can replace the capture between requests. I exercised the actual CSV exporter with a simulated device returning 4096 counts from capture 7 at ±8 g and the status of capture 8 at ±2 g. The file identified capture 7 and reported 0.25 g for a 1 g input. Return calibration and timestamps with the fetch metadata, or reject a status ID mismatch before writing.
- **High. BLE drops bytes while reporting progress.** `firmware/src/proto/ble_transport.cpp:96` returns the requested length when notification retries expire. With a connected peer whose notifications repeatedly fail, session writes keep advancing, the host receives a damaged or missing frame, and a bulk fetch can occupy the protocol task for a second per chunk. Propagate failed writes so the session can abandon the frame and stop the fetch. On the receiving side, `ble_transport.cpp:41` also discards the unsent suffix if the RX stream buffer fills during a blocking command.
- **High on low-memory startup. Audio can start with no ring buffer.** `firmware/src/main.cpp:109` ignores acquisition initialization failure. If ring allocation fails, the board still exposes its microphone. A later change of sample rate reaches `firmware/src/acq/audio_acquisition.cpp:21`, starts the writer with no allocated ring, and its first samples reach the copy in `firmware/src/core/sample_ring.cpp:30`. Separately, failure to allocate the replacement task is discarded, so configure can report success while acquisition is stopped. Gate acquisition operations on successful ring initialization and propagate task-start and recovery failures.
- **Medium. Markers survive a sample-index reset.** `firmware/src/acq/audio_acquisition.cpp:20` resets the ring head to zero on a rate change. `firmware/src/capture/capture_engine.h:106` matches microphone markers solely by sample index. A mark at index 8000 before reconfiguration can appear in a new recording that spans index 8000 after reconfiguration. Include the acquisition generation when matching markers.
- **Medium. A valid analysis-only capture fails raw download with a NumPy exception.** `firmware/src/capture/capture_engine.cpp:35` permits zero raw capacity under memory pressure. Firmware then reports zero available frames. I exercised `host/src/m5sensor/client.py:230` with that response and got `ValueError: need at least one array to concatenate`. Return a correctly shaped empty array and metadata or an explicit device error describing the missing raw buffer.
- **Medium. BLE setup can leave the single connection occupied.** `host/src/m5sensor/ble.py:143` connects before subscription, but records the client only after subscription succeeds. If subscription raises, close has no client to disconnect. Clean up the connected client on that error. On an established link, `host/src/m5sensor/client.py:143` registers a waiter before the transport write and callers enter their cleanup block only after the write returns. A failed write leaves the waiter registered.
- **Medium. File naming can lose or hide raw exports.** `host/src/m5sensor/storage.py:33` uses second-resolution time and a device-local capture ID. Two devices exporting capture 1 in the same second overwrite the same default file and sidecar. At line 46, a custom NPY path without the suffix is extended by NumPy, while the function returns the original path. I verified that the returned path did not exist. Use a unique default filename and return the actual written path.

## Changes introduced by fa9b6eb

- **Governor state crosses cores without synchronization.** `firmware/src/ui/status_screen.h:70` reads the plain `vibState_` byte on core 0 while the UI writes it on core 1. This is a C++ data race. Publish an atomic active flag or use the same lock on both sides. The practical exposure is incorrect clock selection when entering or leaving vibration view. I did not reproduce a clock glitch on hardware.
- **Incoming requests can miss the boost.** `firmware/src/main.cpp:76` probes all links, then line 77 polls them again. If BLE data arrives between the two passes, the request can run at 80 MHz. An ordinary status request can even report 80 MHz despite the stated full-speed behavior. Boost at accepted request dispatch. Host and triggered captures already call the common boost before selecting either sensor at `firmware/src/app/commands.cpp:609`.
- **Clock residency loses a full interval after 49.7 days.** `firmware/src/app/cpu_governor.h:36` and line 58 subtract 32-bit timestamps before accumulating into 64 bits. Keeping a device at one frequency for 50 days loses roughly 49.7 days from that bucket. Use a 64-bit monotonic timestamp for residency.
- **The UI overstates Nyquist power by 6.02 dB.** `firmware/src/ui/status_screen.cpp:430` and line 814 apply the interior-bin factor to every bin. On a sampled alternating signal the Nyquist bin has no distinct negative-frequency partner. The stream analyzer handles this at `firmware/src/dsp/stream_analyzer.cpp:82`. Match its endpoint scaling. This normalization error predates the FFT replacement.
- **Factory flashing clears saved settings.** The contiguous image produced at `tools/merge_firmware.py:47` fills the space from the partition table to boot_app0 with 0xFF, including NVS in both current layouts. Following the flashing instructions at `README.md:298` on an already configured board erases its saved name, brightness, timeout and idle-clock settings. Document the effect and the update method for users who need to keep settings.

## Verification

All nine host tests passed locally. I merged the existing build outputs for each board using esptool 4.11.0 and verified every byte of the bootloader, partition table, boot_app0 and application at its intended offset. This used the local build artifacts. GitHub Actions and a fresh Linux build were not exercised.

I compiled the branch's real-FFT split and tested DC, Nyquist, impulse and deterministic random signals at 256, 512, 1024 and 2048 points against NumPy. Using a portable complex FFT in place of the ESP assembly, the worst amplitude error relative to the reference peak was 3.0 × 10⁻⁶. The table is initialized before either task starts and covers the largest complex transform of 1024 points. The UI and capture paths have separate, aligned input buffers. The project brief supplies the separate StickS3 SIMD, governor and beep measurements. I did not flash or exercise either board.

---

## Response (commit after fa9b6eb)

Every finding was fixed and re-tested on the StickS3:

| finding | fix |
|---|---|
| Raw files can combine two captures | `get_raw` rejects a status whose capture id differs from the fetched one |
| BLE drops bytes while reporting progress | a stalled notify returns 0, so the session abandons the frame after 2 s and fetch stops; RX overflow bytes are counted (`status.rx_dropped`) rather than dropped silently. Also fixed: `Session::writeAll` had the `millis() \| 1` wrap bug, which could abandon a frame at once |
| Audio can start with no ring buffer | `AudioAcquisition::ready()`. The mic is treated as absent (hello, read, capture, configure, watches, screen) unless set up; `setRate` refuses without it and reports a failed task restart |
| Markers survive a sample-index reset | the acquisition generation is stored in markers and captures and matched. On hardware, a marker from before a rate change no longer appears in a capture spanning its index |
| Analysis-only capture breaks raw download | `fetch` returns an empty, correctly shaped int16 array (unit test) |
| BLE setup leaves the connection occupied; waiter leak | disconnect if `start_notify` fails; `_send` removes its waiter if the write raises (unit test) |
| File naming | default names include the device and never overwrite (suffix `_n`); NPY returns the real path (unit test) |
| Governor cross-core read | `vibState_` is `std::atomic<uint8_t>` |
| Requests can miss the boost | `CommandHandler::handle` boosts every request |
| Residency wrap after 49.7 days | 64-bit `esp_timer` milliseconds |
| UI Nyquist +6 dB | DC and Nyquist use a quarter of the interior factor, as the stream analyzer does |
| Factory image erases settings | documented in README, CI and the merge tool, with the app-only update at 0x10000. Verified on hardware: app-only kept name and idle clock, factory reset them |

Tests after the fixes:
- perf regression: 300 requests at the idle clock with 0 failures, 0 dropped samples; IMU capture with 0 overflows;
- watch regression;
- brownout: 0 reboots in 16 beeps;
- BLE: 2 full runs;
- pytest: 12 passed.

## Second round (on 62df108), fixed

| finding | fix |
|---|---|
| Failed fallback mic init spins the reader; failed task start leaves `rate_` changed and a same-rate retry a no-op | `setRate` resets the ring first and returns false (acquisition stays stopped) if the fallback also fails. The reader sleeps a tick when a read returns nothing. `configure` restarts at the same rate when acquisition is stopped. `capture` reports "mic stopped" instead of waiting for samples |
| BLE disconnect mid-fetch: writes count as progress and a reconnect can receive the old transfer | the transport has a link generation, bumped on connect and disconnect. A session records it when a request (or event) starts, and `writeAll` abandons once it changes. On hardware, disconnecting 1 s into a 64000-sample BLE fetch and reconnecting gave the first reply in 89 ms, `tx_abandoned` 0 → 1, and a working capture on the new link |
| Concurrent default-name exports collide | default names are reserved with an exclusive create (`O_CREAT \| O_EXCL`) and a suffix retry. Test: 8 threads save at once, giving 8 distinct readable files |

Retested: rate changes 8/48/16/16 kHz (running, 0 dropped), perf and watch regressions,
pytest 13 passed.

## Third round (on f48e571), fixed

| finding | fix |
|---|---|
| A BLE notify retry can send an old chunk to a new connection | `Transport::writeFor(gen, …)`: BLE reads the handle between generation checks and re-checks the generation before every notify attempt, so a chunk is only sent on the link it was meant for. `Session::writeAll` writes through `writeFor(gen_)` |
| Buffered requests can cross a reconnect | input is bound to the generation it was received under. The session reads the generation once per poll and passes it into `dispatch`. It resets the parser and line state and drops the rest of the buffer if the generation changes, whether during the read or after a request that blocked. A partial frame from the old peer is discarded on the next poll |
| "mic stopped" reported after a successful rollback | separate error: "mic rate change failed; still running at the previous rate" |
| An orphan sidecar can be overwritten | the data file and its `.json` are reserved together with exclusive creates; if the sidecar name is taken, the data reservation is released and the next suffix is tried. Test: an orphan sidecar is left untouched |

Hardware check for the crossing case: in one BLE write, a 3 s capture request and a status
request; disconnect 0.8 s in; reconnect; listen 5 s; then send our own status.
- f48e571 (control): the new link received 778 unsolicited bytes, the old status reply (seq 2).
- this commit: 0 bytes received, and our own request answered (seq 5), 3 of 3 runs.

Also retested: perf, watch, rate-change and marker regressions; BLE end to end; pytest 14 passed.

## Fourth round (on d72f1ad), fixed

| finding | fix |
|---|---|
| Generation check and notify are separate, so a reused handle can receive an old chunk | `linkMtx`: the connect and disconnect callbacks change handle and generation under it, and each send attempt checks the generation and queues the notify under it (the retry wait is outside). NimBLE runs GAP callbacks on the host task without its host lock, and a handle is only reused after the old peer's disconnect callback has run. So a send that passed the check cannot reach a new peer |
| `framed_` survives a reconnect, so events go to a new peer that never sent a framed request | `Session::framed()` is true only in the link generation that set it |
| A zero-byte `.json` sidecar without meta | the sidecar is reserved only when it will be written; without meta, names with an existing sidecar are skipped. Test added |

Hardware (BLE, via Terminal.app):
- peer A speaks framed and disconnects; peer B connects and an event fires: B gets nothing. After B's own framed request, the next event reaches B (2 of 2 runs);
- crossing test: 0 bytes leaked, own reply received (3 of 3);
- BLE end to end, plus the perf, watch, rate and marker regressions;
- pytest 15 passed.

## Fifth round (on 5e02fbd), fixed

| finding | fix |
|---|---|
| An event that qualified for peer A could be tagged with B's generation if B connected in between | `Session::sendEvent` returns if not framed and tags the event with `framedGen_`, the generation that qualified, so `writeFor` drops it once the link has moved on |

Retested: reconnected-peer events (none before its framed request, delivered after), BLE
end to end, watch and perf regressions, pytest 15 passed.
