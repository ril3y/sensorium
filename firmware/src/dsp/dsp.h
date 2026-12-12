#pragma once
// Generic signal processing on int16 PCM blocks. Nothing here knows what the signal means.
//
// Levels are in dBFS relative to a full-scale sine: a full-scale sine gives 0 dBFS
// in stats.rmsDbfs (+3 dB crest), in its spectrum peak and in a band containing it.

#include <stddef.h>
#include <stdint.h>
#include <math.h>

namespace dsp {

struct Stats {
    float dc;          // mean, counts
    float rms;         // AC RMS, counts
    float peak;        // max |x - dc|, counts
    float crest;       // peak / rms
    float rmsDbfs;     // relative to full-scale sine RMS
    float peakDbfs;    // relative to full scale
};
Stats computeStats(const int16_t* x, size_t n);

inline bool isPow2(size_t n) { return n && !(n & (n - 1)); }
inline float powerToDb(float p) { return 10.0f * log10f(p > 1e-20f ? p : 1e-20f); }

// In-place complex radix-2 FFT. n must be a power of two. Portable reference version.
void fft(float* re, float* im, size_t n);

// Set up the accelerated FFT (Espressif esp-dsp: SIMD on the ESP32-S3, assembly on the
// ESP32) for real FFTs up to maxN points. Call once before tasks use realFftPower.
// Without it (or if it fails) realFftPower uses the portable fft().
bool init(size_t maxN);
const char* fftBackend();   // "esp-dsp" or "c"

// Power spectrum of n real samples: on return pw[k] = |X[k]|^2 for k = 0..n/2 (unscaled
// DFT). x (n floats, 16-byte aligned for the fast path) is destroyed; pw must hold n
// floats (it is scratch for the portable path). allowFast=false forces the portable path.
void realFftPower(float* x, float* pw, size_t n, bool allowFast = true);

// Welch-averaged single-sided power spectrum (Hann window, 50% overlap, DC removed).
// power must hold fftSize/2 + 1 floats. Normalized so a sine of amplitude A (fraction
// of full scale) gives A^2 in its peak bin. Returns segments averaged (0 = input too short).
size_t welchPower(const int16_t* x, size_t n, size_t fftSize, float* power);

// Hann window equivalent noise bandwidth, in bins. Divide summed bin powers by this.
constexpr float kHannEnbw = 1.5f;

// Power in [loHz, hiHz) from a welchPower spectrum, as a sine-equivalent level.
float bandPower(const float* power, size_t nBins, float binHz, float loHz, float hiHz);

struct Peak {
    float freqHz;   // parabolic-interpolated
    float dbfs;
};
// Top-k local maxima above minHz, strongest first. Returns the count found.
size_t findPeaks(const float* power, size_t nBins, float binHz, float minHz, Peak* out, size_t k);

}  // namespace dsp
