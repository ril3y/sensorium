#pragma once
// CPU clock governor: full speed (240 MHz) while there is work, a lower idle clock after a
// few quiet seconds. Work = a host request arriving, a capture, or a view that streams
// (signalled by boost() / update(busy)). The prebuilt Arduino core has no automatic
// frequency scaling or light sleep (CONFIG_PM_ENABLE is off), so this switches the clock
// itself. 80 MHz is the floor: Bluetooth, USB and the 80 MHz peripheral bus (I2C, I2S,
// SPI, UART clocks) all keep working unchanged at 80, 160 and 240.
//
// Only the protocol task calls these.

#include <Arduino.h>
#include <esp_timer.h>

class CpuGovernor {
public:
    static constexpr uint32_t kMaxMhz = 240;
    static constexpr uint32_t kQuietMs = 3000;   // idle this long before slowing down

    static bool validMhz(uint32_t m) { return m == 80 || m == 160 || m == 240; }

    void begin(uint32_t idleMhz) {
        idleMhz_ = validMhz(idleMhz) ? idleMhz : kMaxMhz;
        cur_ = getCpuFrequencyMhz();
        lastBusyMs_ = millis();
        since_ = nowMs();
    }
    void setIdleMhz(uint32_t m) {
        if (validMhz(m)) idleMhz_ = m;
        boost();   // re-evaluated after the quiet period
    }
    uint32_t idleMhz() const { return idleMhz_; }
    // Milliseconds spent at 80 / 160 / 240 MHz since boot (a request always runs at 240, so
    // this is how to see the idle clock at work).
    uint64_t msAt(uint32_t mhz) const {
        int i = idx(mhz);
        if (i < 0) return 0;
        uint64_t v = ms_[i];
        if (i == idx(cur_)) v += nowMs() - since_;
        return v;
    }
    uint32_t currentMhz() const { return cur_; }

    // Work is starting now: go to full speed at once.
    void boost() {
        lastBusyMs_ = millis();
        if (cur_ != kMaxMhz) set(kMaxMhz);
    }
    // Called every loop: busy keeps full speed; otherwise drop after kQuietMs.
    void update(bool busy) {
        if (busy) return boost();
        if (cur_ != idleMhz_ && millis() - lastBusyMs_ > kQuietMs) set(idleMhz_);
    }

private:
    static int idx(uint32_t m) { return m == 80 ? 0 : m == 160 ? 1 : m == 240 ? 2 : -1; }
    // 64-bit milliseconds: residency totals must not wrap after 49.7 days like millis().
    static uint64_t nowMs() { return (uint64_t)esp_timer_get_time() / 1000; }
    void set(uint32_t m) {
        const uint64_t now = nowMs();
        const int i = idx(cur_);
        if (setCpuFrequencyMhz(m)) {
            if (i >= 0) ms_[i] += now - since_;
            since_ = now;
            cur_ = m;
        }
    }
    uint32_t idleMhz_ = kMaxMhz, cur_ = kMaxMhz, lastBusyMs_ = 0;
    uint64_t since_ = 0;
    uint64_t ms_[3] = {0, 0, 0};
};
