// Entry point. Board-agnostic: the board is chosen at build time (platformio.ini env).
//
// Core 1: audio acquisition task (and later IMU polling).
// Core 0: protocol task: every link (serial, BLE) gets its own Session, all sharing one
//         CommandHandler and polled from this one task, so commands never run concurrently.
//         BLE stack (NimBLE host task).
//         status screen task (lowest priority), if the board has a display.

#include <Arduino.h>

#include "hal/board.h"
#include "drivers/mic/mic.h"
#include "drivers/display/display.h"
#include "acq/audio_acquisition.h"
#include "capture/capture_engine.h"
#include "proto/serial_transport.h"
#include "proto/usb_jtag_transport.h"
#include "proto/ble_transport.h"
#include "proto/session.h"
#include "app/commands.h"
#include "dsp/dsp.h"
#include "app/button_events.h"
#include "app/cpu_governor.h"
#include "app/identity.h"
#include "drivers/imu/imu_lease.h"
#include "ui/status_screen.h"
#include "dsp/stream_analyzer.h"

namespace {

constexpr uint32_t kSerialBaud = 750000;
constexpr int      kAcqCore = 1;
constexpr int      kProtoCore = 0;
constexpr int      kUiCore = 1;     // with acquisition (top priority there): keeps core 0 for protocol + BLE
constexpr size_t   kProtoStack = 12288;
// Heap kept free after the raw capture buffer: the protocol task stack, streaming-analysis
// scratch for the largest fft_size, and JSON documents / BLE runtime buffers.
const size_t       kHeapReserve = kProtoStack + dsp::StreamAnalyzer::scratchBytes(2048) + 12 * 1024;

AudioAcquisition audio;
CaptureEngine    captures;
#if M5_USB_JTAG_CONSOLE
UsbJtagTransport serialLink;   // native USB (ESP32-S3)
#else
SerialTransport  serialLink(Serial, kSerialBaud);
#endif
CommandHandler   handler(board(), audio, captures);
ImuLease         imuLease;      // IMU FIFO stream: host capture vs. the vibration view
CpuGovernor      governor;      // CPU clock: full speed with work, lower when idle
UiOutput*        gUi = nullptr; // the screen, if any
Session          serialSession(serialLink, handler);
#if M5_HAS_BLE
BleTransport     bleLink("sensorium");
Session          bleSession(bleLink, handler);
#endif

struct Link {
    const char* label;     // short name for the screen
    Transport*  transport;
    Session*    session;
    bool        up;        // begin() succeeded
};
Link links[] = {
    {"USB", &serialLink, &serialSession, false},
#if M5_HAS_BLE
    {"BLE", &bleLink, &bleSession, false},
#endif
};
ButtonEvents buttons(board());

void protocolTask(void*) {
    static JsonDocument ev;
    for (;;) {
        // A request arriving: full CPU speed before it is handled.
        for (Link& l : links)
            if (l.up && l.transport->available() > 0) governor.boost();
        for (Link& l : links) if (l.up) l.session->poll();
        // Button events go to every link a host is attached to (it spoke the framed
        // protocol and is still collecting), between requests so they never split a reply.
        auto broadcast = [&]() {
            for (Link& l : links)
                if (l.up && l.session->framed() && l.transport->connected()) l.session->sendEvent(ev);
        };
        while (buttons.poll(ev)) broadcast();
        // Watches (device-side triggers); a triggered capture runs inside this call.
        while (handler.pollWatches(ev)) broadcast();
        governor.update(gUi && gUi->needsFullSpeed());
        vTaskDelay(1);
    }
}

}  // namespace

void setup() {
    links[0].up = serialLink.begin();
    board().begin();
    imuLease.begin();
    dsp::init(2048);
    // Idle CPU clock: 80 MHz where tested (ESP32-S3); full speed elsewhere until verified.
#if CONFIG_IDF_TARGET_ESP32S3
    governor.begin(settingU32("cpu_idle", 80));
#else
    governor.begin(settingU32("cpu_idle", 240));
#endif
    handler.setGovernor(&governor);   // accelerated FFT tables (largest fft_size), before any task uses them
    handler.setImuLease(&imuLease);

    if (Mic* m = board().mic()) {
        // On failure (e.g. no memory for the ring) audio.ready() stays false and the mic is
        // treated as absent everywhere (hello leaves it out).
        audio.begin(*m, board().caps().micDefaultRateHz, board().caps().ringSamples, kAcqCore);
    }

#if M5_HAS_BLE
    links[1].up = bleLink.begin();
#endif
    handler.addLink(serialLink.name(), nullptr);
#if M5_HAS_BLE
    if (links[1].up) handler.addLink(bleLink.name(), bleLink.deviceName());
#endif

    if (Display* d = board().display()) {
        StatusSources src{};
        src.audio = audio.ready() ? &audio : nullptr;
        src.captures = &captures;
        src.power = board().power();
        src.board = &board();
        src.imu = board().imu();
        src.imuLease = &imuLease;
        for (const Link& l : links) {
            if (l.up && src.linkCount < StatusSources::kMaxLinks)
                src.links[src.linkCount++] = {l.label, l.session, l.transport};
        }
        static StatusScreen screen(*d, src);
        const uint32_t scr = settingU32("screen", 60u << 24);   // brightness << 24 | timeout_s
        screen.setScreenConfig(scr >> 24, scr & 0xFFFFFF);
        // Every debounced press (A, B, power) goes to the screen once: wake / cycle views.
        buttons.setPressHook([](void* ui, int8_t idx) { static_cast<StatusScreen*>(ui)->buttonPressed(idx); },
                             &screen);
        handler.setUi(&screen);
        gUi = &screen;
        screen.start(kUiCore);
#if M5_HAS_BLE
        if (links[1].up) {   // tell the user what to look for when scanning
            char msg[40];
            snprintf(msg, sizeof msg, "BLE: %s", bleLink.deviceName());
            screen.showText(msg, 10000, "info");
        }
#endif
    }

    // The raw capture buffer takes what is left (up to the board's budget) once the radio
    // stacks and the UI are up, keeping a reserve for the protocol task and analysis.
    // Analysis streams, so this only bounds how much raw audio fetch can return.
    captures.begin(audio, board().caps().captureBufferBytes, kHeapReserve);

    buttons.start(kProtoCore);
    xTaskCreatePinnedToCore(protocolTask, "proto", kProtoStack, nullptr, 5, nullptr, kProtoCore);
}

void loop() {
    vTaskDelete(nullptr);   // all work runs in the tasks above
}
