#pragma once
// ES8311 mono codec on one ESP32 I2S port in full duplex: the ADC is the board's mic
// (Mic interface), the DAC drives the speaker (tone()). Both run at the same sample rate,
// so a tone can be played while recording (useful for self-tests).
//
// The codec is clocked from BCLK (32 x fs for 16-bit stereo frames), so any sample rate
// works without changing codec clock registers. Register values from M5Unified (MIT).

#include <driver/i2s.h>
#include "drivers/mic/mic.h"
#include "drivers/bus/i2c_bus.h"

struct Es8311Pins {
    int mclk, bclk, ws, dout, din;
};

class Es8311Audio : public Mic {
public:
    static constexpr uint8_t kDefaultAddr = 0x18;
    static constexpr int kDmaBufLen = 256;
    static constexpr int kDmaBufCount = 8;

    // amp: switches the speaker amplifier (may be nullptr).
    Es8311Audio(I2cBus& bus, const Es8311Pins& pins, i2s_port_t port,
                void (*amp)(void* ctx, bool on), void* ampCtx, uint8_t addr = kDefaultAddr)
        : bus_(bus), pins_(pins), port_(port), amp_(amp), ampCtx_(ampCtx), addr_(addr) {}

    const char* name() const override { return "ES8311"; }
    bool begin(uint32_t sampleRateHz) override;
    void end() override;
    uint32_t sampleRateHz() const override { return rate_; }
    size_t read(int16_t* buf, size_t maxSamples, uint32_t timeoutMs) override;
    uint32_t droppedSamples() const override { return dropped_; }

    bool hasGain() const override { return true; }
    bool setGainDb(float db) override;
    float gainDb() const override { return gainDb_; }
    float maxGainDb() const override { return 32.0f; }

    // Plays a sine tone; blocks for ms. Needs the I2S port running (begin()).
    bool tone(uint32_t hz, uint32_t ms, float amplitude = 0.5f);
    // Which stereo slot carries the ADC (0 = first word of the frame). Fixed per board.
    void setMicSlot(int slot) { slot_ = slot; }

private:
    bool initCodec();
    bool wr(uint8_t reg, uint8_t v) { return bus_.writeReg(addr_, reg, v); }

    I2cBus& bus_;
    Es8311Pins pins_;
    i2s_port_t port_;
    void (*amp_)(void*, bool);
    void* ampCtx_;
    uint8_t addr_;
    uint32_t rate_ = 0;
    bool running_ = false, codecOk_ = false;
    int slot_ = 0;
    float gainDb_ = 24.0f;
    QueueHandle_t events_ = nullptr;
    volatile uint32_t dropped_ = 0;
    int16_t frames_[2 * kDmaBufLen];   // rx scratch: L,R interleaved
};
