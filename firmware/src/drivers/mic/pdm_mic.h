#pragma once
// PDM MEMS microphone on the ESP32 I2S peripheral (DMA-driven).
//
// The peripheral runs in stereo and read() keeps one slot. The ESP32's mono modes are
// broken for PDM: ONLY_RIGHT alternates between two differently-offset sample streams,
// which puts a mirror image of every tone at (rate/2 - f) and a tone at rate/2; ALL_RIGHT
// doubles the rate. In stereo both slots carry the mic (the idle clock edge holds the
// line), so one slot is a clean mono stream at the configured rate.
#include "mic.h"
#include <driver/i2s.h>

class PdmMic : public Mic {
public:
    static constexpr int kDmaBufLen = 256;
    static constexpr int kDmaBufCount = 8;

    PdmMic(const char* partName, int clkPin, int dataPin, i2s_port_t port = I2S_NUM_0)
        : part_(partName), clk_(clkPin), data_(dataPin), port_(port) {}

    const char* name() const override { return part_; }
    bool begin(uint32_t sampleRateHz) override;
    void end() override;
    uint32_t sampleRateHz() const override { return rate_; }
    size_t read(int16_t* buf, size_t maxSamples, uint32_t timeoutMs) override;
    uint32_t droppedSamples() const override { return dropped_; }

private:
    const char* part_;
    int clk_, data_;
    i2s_port_t port_;
    uint32_t rate_ = 0;
    bool running_ = false;
    QueueHandle_t events_ = nullptr;
    volatile uint32_t dropped_ = 0;
    int16_t frames_[2 * kDmaBufLen];   // stereo scratch: L,R interleaved
};
