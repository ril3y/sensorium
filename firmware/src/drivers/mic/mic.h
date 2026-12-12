#pragma once
// Abstract microphone producing signed 16-bit mono PCM.

#include <stddef.h>
#include <stdint.h>

class Mic {
public:
    virtual ~Mic() = default;
    virtual const char* name() const = 0;
    virtual bool begin(uint32_t sampleRateHz) = 0;
    virtual void end() = 0;
    virtual uint32_t sampleRateHz() const = 0;
    // Blocks up to timeoutMs. Returns the number of samples written to buf.
    virtual size_t read(int16_t* buf, size_t maxSamples, uint32_t timeoutMs) = 0;
    // Samples lost because the reader fell behind (cumulative since boot).
    virtual uint32_t droppedSamples() const { return 0; }

    // Input gain, for parts that have one (codecs). Returns false if unsupported/out of range.
    virtual bool hasGain() const { return false; }
    virtual bool setGainDb(float /*db*/) { return false; }
    virtual float gainDb() const { return 0; }
    virtual float maxGainDb() const { return 0; }
};
