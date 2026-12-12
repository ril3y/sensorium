#pragma once
// Transport over the ESP32-S3's built-in USB-Serial/JTAG port, driving its 64-byte FIFOs
// directly (no interrupts, no ring buffers, no driver).
//
// Why not Serial (Arduino HWCDC): it guesses whether a host is listening and, when it
// guesses wrong, discards writes while reporting them as sent. That lost ~10% of replies.
// Polling the FIFO cannot lose data: on the way in, the hardware NAKs the host until we
// drain the FIFO; on the way out, we only advance after the FIFO accepted the bytes, and
// the host collects them at its own pace. The one case where bytes are given up is when
// nothing has been collected for kStallMs (port closed / cable pulled); then writes fail
// fast until the host reads again, so a missing host never stalls the other links.
//
// Build with ARDUINO_USB_CDC_ON_BOOT=0 so HWCDC doesn't claim the peripheral.

#include <sdkconfig.h>
#include "transport.h"

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32C3
#define M5_HAS_USB_JTAG 1

class UsbJtagTransport : public Transport {
public:
    static constexpr uint32_t kStallMs = 1000;

    const char* name() const override { return "serial"; }
    bool begin() override { return true; }
    // False after a stall (no host collecting) until the host reads or sends again.
    bool connected() const override { return !stalled_; }
    int available() override;
    int read(uint8_t* buf, size_t len) override;
    size_t write(const uint8_t* buf, size_t len) override;

    bool stalled() const { return stalled_; }
    uint32_t stallCount() const { return stalls_; }

private:
    uint8_t stage_[64];
    size_t stageLen_ = 0, stagePos_ = 0;
    volatile bool stalled_ = false;
    uint32_t stalls_ = 0;
};
#endif
