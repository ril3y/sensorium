#include "stream_analyzer.h"

#include <esp_heap_caps.h>
#include <stdlib.h>
#include <string.h>

namespace dsp {

size_t StreamAnalyzer::scratchBytes(size_t n) {
    return n * sizeof(int16_t) + 3 * n * sizeof(float) + (n / 2 + 1) * sizeof(float);
}

bool StreamAnalyzer::begin(size_t fftSize, bool withSpectrum) {
    release();
    count_ = 0;
    sum_ = sumSq_ = 0;
    min_ = 32767;
    max_ = -32768;
    finished_ = false;
    segs_ = 0;
    fill_ = 0;
    n_ = fftSize;
    if (!withSpectrum) return true;
    if (!isPow2(fftSize)) return false;

    seg_ = (int16_t*)malloc(n_ * sizeof(int16_t));
    // 16-byte aligned: the ESP32-S3's SIMD FFT requires it.
    re_ = (float*)heap_caps_aligned_alloc(16, n_ * sizeof(float), MALLOC_CAP_8BIT);
    im_ = (float*)heap_caps_aligned_alloc(16, n_ * sizeof(float), MALLOC_CAP_8BIT);
    win_ = (float*)malloc(n_ * sizeof(float));
    power_ = (float*)calloc(bins(), sizeof(float));
    if (!seg_ || !re_ || !im_ || !win_ || !power_) {
        release();
        return false;
    }
    wsum_ = 0;
    for (size_t i = 0; i < n_; ++i) {
        win_[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / n_);
        wsum_ += win_[i];
    }
    return true;
}

void StreamAnalyzer::push(const int16_t* x, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        int32_t v = x[i];
        sum_ += v;
        sumSq_ += (double)v * v;
        if (v < min_) min_ = v;
        if (v > max_) max_ = v;
    }
    count_ += n;

    if (!seg_) return;
    while (n) {
        size_t take = n_ - fill_;
        if (take > n) take = n;
        memcpy(seg_ + fill_, x, take * sizeof(int16_t));
        fill_ += take;
        x += take;
        n -= take;
        if (fill_ == n_) {
            processSegment();
            memmove(seg_, seg_ + n_ / 2, (n_ / 2) * sizeof(int16_t));   // 50% overlap
            fill_ = n_ / 2;
        }
    }
}

void StreamAnalyzer::processSegment() {
    double mean = 0;
    for (size_t i = 0; i < n_; ++i) mean += seg_[i];
    mean /= n_;
    for (size_t i = 0; i < n_; ++i) {
        re_[i] = (float)((seg_[i] - mean) / 32768.0) * win_[i];
    }
    realFftPower(re_, im_, n_);
    const size_t nb = bins();
    const float inv = 1.0f / (wsum_ * wsum_);
    for (size_t k = 0; k < nb; ++k) {
        float p = im_[k] * inv;
        if (k != 0 && k != n_ / 2) p *= 4.0f;       // single-sided (amplitude x2)
        power_[k] += p;
    }
    ++segs_;
}

void StreamAnalyzer::finish() {
    if (finished_) return;
    finished_ = true;
    if (power_ && segs_) {
        for (size_t k = 0; k < bins(); ++k) power_[k] /= segs_;
    }
    free(seg_); seg_ = nullptr;
    heap_caps_aligned_free(re_);  re_ = nullptr;
    heap_caps_aligned_free(im_);  im_ = nullptr;
    free(win_); win_ = nullptr;
}

void StreamAnalyzer::release() {
    finish();
    free(power_);
    power_ = nullptr;
    segs_ = 0;
}

Stats StreamAnalyzer::stats() const {
    Stats s = {};
    if (!count_) return s;
    double mean = sum_ / count_;
    double var = sumSq_ / count_ - mean * mean;
    s.dc = mean;
    s.rms = var > 0 ? sqrt(var) : 0;
    double pk = max_ - mean;
    if (mean - min_ > pk) pk = mean - min_;
    s.peak = pk;
    s.crest = s.rms > 0 ? s.peak / s.rms : 0;
    const float fsRms = 32768.0f / sqrtf(2.0f);
    s.rmsDbfs = 20.0f * log10f(s.rms > 1e-6f ? s.rms / fsRms : 1e-10f);
    s.peakDbfs = 20.0f * log10f(s.peak > 1e-6f ? s.peak / 32768.0f : 1e-10f);
    return s;
}

}  // namespace dsp
