#pragma once
// Incremental analysis of an int16 sample stream: time-domain stats and a Welch power
// spectrum (Hann window, 50% overlap, per-segment DC removal), fed block by block as
// samples arrive. Memory is O(fftSize), independent of how long the stream runs, so a
// capture can be analysed without first buffering it.
//
// Results match dsp::computeStats / dsp::welchPower on the same samples.

#include <stddef.h>
#include <stdint.h>
#include "dsp.h"

namespace dsp {

class StreamAnalyzer {
public:
    StreamAnalyzer() = default;
    ~StreamAnalyzer() { release(); }
    StreamAnalyzer(const StreamAnalyzer&) = delete;
    StreamAnalyzer& operator=(const StreamAnalyzer&) = delete;

    // Starts a new analysis. withSpectrum=false skips the FFT (stats only, no allocation).
    // Returns false if fftSize is not a power of two or memory is short.
    bool begin(size_t fftSize, bool withSpectrum);
    void push(const int16_t* x, size_t n);
    // Averages the spectrum and frees the FFT scratch; results stay readable.
    void finish();
    void release();   // frees everything

    bool   hasSpectrum() const { return power_ != nullptr && finished_ && segs_ > 0; }
    size_t fftSize() const { return n_; }
    size_t bins() const { return n_ / 2 + 1; }
    size_t segments() const { return segs_; }
    const float* power() const { return power_; }   // valid after finish(), bins() entries
    size_t samples() const { return count_; }
    Stats stats() const;

    // Scratch bytes needed during an analysis of this size (for memory planning).
    static size_t scratchBytes(size_t fftSize);

private:
    void processSegment();

    size_t n_ = 0;
    int16_t* seg_ = nullptr;     // n_ samples, filled with 50% overlap
    size_t fill_ = 0;
    float* re_ = nullptr;
    float* im_ = nullptr;
    float* win_ = nullptr;
    float* power_ = nullptr;     // accumulated, then averaged in finish()
    float wsum_ = 0;
    size_t segs_ = 0;
    bool finished_ = false;

    size_t count_ = 0;
    double sum_ = 0, sumSq_ = 0;
    int32_t min_ = 0, max_ = 0;
};

}  // namespace dsp
