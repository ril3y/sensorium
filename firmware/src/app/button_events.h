#pragma once
// Turns button state into events for the host. Buttons are scanned by a small task of their
// own (so presses during a long capture or fetch are not lost); the protocol task drains
// the queue with poll() and sends each event on every link with a host attached
// (Session::sendEvent), so events never interleave with a reply.
//
// Event JSON: {"event":"button","button":"A","action":"press"|"release"|"long",
//              "held_ms":N (release, long),"uptime_ms":N}
//   Every button, including a power button read through the power chip ("power"), reports
//   press, release and long ("long" fires once at kLongMs while held). The power button is
//   polled every 50 ms; a tap shorter than that still reports press + release.

#include <ArduinoJson.h>
#include <freertos/FreeRTOS.h>
#include <stdint.h>

class Board;

class ButtonEvents {
public:
    static constexpr uint32_t kDebounceMs = 20;
    static constexpr uint32_t kLongMs = 1000;

    explicit ButtonEvents(Board& b) : b_(b) {}

    // Starts the scanning task.
    void start(int core);
    // Called (from the scanning task) on every press; idx -1 = the power button.
    void setPressHook(void (*fn)(void* ctx, int8_t idx), void* ctx) { hook_ = fn; hookCtx_ = ctx; }
    // Returns true and fills ev (cleared first) when an event is queued; call again until
    // false to drain. Any task.
    bool poll(JsonDocument& ev);

private:
    struct Pending {
        int8_t button;      // index, or -1 for the power button
        uint8_t action;
        uint32_t heldMs, atMs;
    };
    enum : uint8_t { kPress, kRelease, kLong };
    static constexpr int kMaxButtons = 4;
    static constexpr int kQueue = 32;   // ~10 s of steady tapping while the host is busy

    static void taskEntry(void* self);
    void scan(uint32_t now);
    void push(int8_t button, uint8_t action, uint32_t heldMs, uint32_t now);

    Board& b_;
    struct Btn {
        bool down = false, raw = false, longSent = false;
        uint32_t rawSinceMs = 0, downAtMs = 0;
    } btn_[kMaxButtons];
    void edge(int8_t idx, Btn& s, bool down, uint32_t now);
    Btn power_;
    uint32_t nextPowerMs_ = 0;
    Pending q_[kQueue];
    int qHead_ = 0, qLen_ = 0;
    portMUX_TYPE qMux_ = portMUX_INITIALIZER_UNLOCKED;
    void (*hook_)(void*, int8_t) = nullptr;
    void* hookCtx_ = nullptr;
};
