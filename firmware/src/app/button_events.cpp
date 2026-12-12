#include "button_events.h"

#include <Arduino.h>
#include "hal/board.h"

namespace {
constexpr uint32_t kScanMs = 5;
constexpr uint32_t kPowerPollMs = 50;    // over I2C; the chip latches short taps for us
const char* const kActions[] = {"press", "release", "long"};
}  // namespace

void ButtonEvents::start(int core) {
    // Above the protocol task (5): scanning is a few µs every 5 ms, and a long USB fetch
    // that keeps the link busy must not starve it and swallow a whole press.
    xTaskCreatePinnedToCore(taskEntry, "buttons", 3072, this, 6, nullptr, core);
}

void ButtonEvents::taskEntry(void* self) {
    auto* b = static_cast<ButtonEvents*>(self);
    for (;;) {
        b->scan(millis());
        vTaskDelay(pdMS_TO_TICKS(kScanMs));
    }
}

void ButtonEvents::push(int8_t button, uint8_t action, uint32_t heldMs, uint32_t now) {
    portENTER_CRITICAL(&qMux_);
    if (qLen_ == kQueue) {                // full: drop the oldest
        qHead_ = (qHead_ + 1) % kQueue;
        --qLen_;
    }
    q_[(qHead_ + qLen_) % kQueue] = {button, action, heldMs, now};
    ++qLen_;
    portEXIT_CRITICAL(&qMux_);
}

void ButtonEvents::scan(uint32_t now) {
    {
        int n = b_.buttonCount();
        if (n > kMaxButtons) n = kMaxButtons;
        for (int i = 0; i < n; ++i) {
            Btn& s = btn_[i];
            bool raw = b_.buttonDown(i);
            if (raw != s.raw) {
                s.raw = raw;
                s.rawSinceMs = now;
            }
            if (s.raw != s.down && now - s.rawSinceMs >= kDebounceMs) edge(i, s, s.raw, now);
            if (s.down && !s.longSent && now - s.downAtMs >= kLongMs) {
                s.longSent = true;
                push(i, kLong, now - s.downAtMs, now);
            }
        }
    }
    if (b_.hasPowerButton() && (int32_t)(now - nextPowerMs_) >= 0) {
        nextPowerMs_ = now + kPowerPollMs;
        bool down, since;
        if (b_.readPowerButton(down, since)) {
            Btn& s = power_;
            if (since && !s.down && !down) {          // tapped and released between polls
                edge(-1, s, true, now);
                edge(-1, s, false, now);
            } else if (since && s.down && down) {     // released and pressed again between polls
                edge(-1, s, false, now);
                edge(-1, s, true, now);
            } else if (since && s.down && !down) {    // released, tapped again, released
                edge(-1, s, false, now);
                edge(-1, s, true, now);
                edge(-1, s, false, now);
            } else if (down != s.down) {
                edge(-1, s, down, now);
            }
            if (s.down && !s.longSent && now - s.downAtMs >= kLongMs) {
                s.longSent = true;
                push(-1, kLong, now - s.downAtMs, now);
            }
        }
    }
}

void ButtonEvents::edge(int8_t idx, Btn& s, bool down, uint32_t now) {
    s.down = down;
    if (down) {
        s.downAtMs = now;
        s.longSent = false;
        push(idx, kPress, 0, now);
        if (hook_) hook_(hookCtx_, idx);
    } else {
        push(idx, kRelease, now - s.downAtMs, now);
    }
}

bool ButtonEvents::poll(JsonDocument& ev) {
    portENTER_CRITICAL(&qMux_);
    if (qLen_ == 0) {
        portEXIT_CRITICAL(&qMux_);
        return false;
    }
    const Pending p = q_[qHead_];
    qHead_ = (qHead_ + 1) % kQueue;
    --qLen_;
    portEXIT_CRITICAL(&qMux_);
    ev.clear();
    ev["event"] = "button";
    ev["button"] = p.button < 0 ? "power" : b_.buttonName(p.button);
    ev["action"] = kActions[p.action];
    if (p.action == kRelease || p.action == kLong) ev["held_ms"] = p.heldMs;
    ev["uptime_ms"] = p.atMs;
    return true;
}
