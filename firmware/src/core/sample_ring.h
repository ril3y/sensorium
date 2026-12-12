#pragma once
// Single-producer ring of int16 samples addressed by absolute sample index
// (index 0 = first sample since the last reset). Readers on another core copy
// out ranges by index; a read that races the writer and loses data fails cleanly.

#include <stddef.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>

class SampleRing {
public:
    // Largest block the producer writes at once; reads keep this much distance
    // from the overwrite edge.
    static constexpr size_t kMaxWriteBlock = 1024;

    bool begin(size_t capacityPow2);
    void reset();

    size_t capacity() const { return cap_; }
    // Oldest index a reader can still safely start at, given the current head.
    size_t usableHistory() const { return cap_ - kMaxWriteBlock; }

    void write(const int16_t* src, size_t n, int64_t endTimeUs);
    uint64_t head() const;  // total samples written since reset

    // Copies [start, start+n). False if any part is not yet written or already overwritten.
    bool read(uint64_t start, int16_t* dst, size_t n) const;

    // Device time (esp_timer, us) of sample idx, from the latest block's timestamp.
    int64_t timeOf(uint64_t idx, uint32_t rateHz) const;

private:
    int16_t* buf_ = nullptr;
    size_t cap_ = 0, mask_ = 0;
    uint64_t head_ = 0;
    int64_t anchorUs_ = 0;
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
