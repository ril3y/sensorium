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
#include "app/button_events.h"
#include "app/identity.h"
#include "drivers/imu/imu_lease.h"
#include "ui/status_screen.h"
#include "dsp/stream_analyzer.h"

namespace {

constexpr uint32_t kSerialBaud = 750000;
constexpr int      kAcqCore = 1;
constexpr int      kProtoCore = 0;
constexpr int      kUiCore = 0;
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
Session          serialSession(serialLink, handler);
#if M5_HAS_BLE
BleTransport     bleLink("m5sensor");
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
        vTaskDelay(1);
    }
}

}  // namespace

void setup() {
    links[0].up = serialLink.begin();
    board().begin();
    imuLease.begin();
    handler.setImuLease(&imuLease);

    if (Mic* m = board().mic()) {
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
        src.audio = board().mic() ? &audio : nullptr;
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
