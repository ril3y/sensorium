#include "dsp.h"
#include "stream_analyzer.h"
#include <stdlib.h>
#include <string.h>

namespace dsp {

Stats computeStats(const int16_t* x, size_t n) {
    Stats s = {};
    if (!n) return s;
    double sum = 0;
    for (size_t i = 0; i < n; ++i) sum += x[i];
    double mean = sum / n, sq = 0, pk = 0;
    for (size_t i = 0; i < n; ++i) {
        double v = x[i] - mean;
        sq += v * v;
        double a = fabs(v);
        if (a > pk) pk = a;
    }
    s.dc = mean;
    s.rms = sqrt(sq / n);
    s.peak = pk;
    s.crest = s.rms > 0 ? s.peak / s.rms : 0;
    const float fsRms = 32768.0f / sqrtf(2.0f);
    s.rmsDbfs = 20.0f * log10f(s.rms > 1e-6f ? s.rms / fsRms : 1e-10f);
    s.peakDbfs = 20.0f * log10f(s.peak > 1e-6f ? s.peak / 32768.0f : 1e-10f);
    return s;
}

void fft(float* re, float* im, size_t n) {
    // Bit-reversal permutation.
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * M_PI / len;
        float wr = cos(ang), wi = sin(ang);
        size_t half = len >> 1;
        for (size_t i = 0; i < n; i += len) {
            float cr = 1.0f, ci = 0.0f;
            for (size_t k = 0; k < half; ++k) {
                size_t a = i + k, b = a + half;
                float tr = re[b] * cr - im[b] * ci;
                float ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr;        im[a] += ti;
                float ncr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = ncr;
            }
        }
    }
}

size_t welchPower(const int16_t* x, size_t n, size_t N, float* power) {
    if (!isPow2(N) || n < N) return 0;
    StreamAnalyzer a;
    if (!a.begin(N, true)) return 0;
    a.push(x, n);
    a.finish();
    memcpy(power, a.power(), a.bins() * sizeof(float));
    return a.segments();
}

float bandPower(const float* power, size_t nBins, float binHz, float loHz, float hiHz) {
    double sum = 0;
    for (size_t k = 1; k < nBins; ++k) {
        float f = k * binHz;
        if (f >= loHz && f < hiHz) sum += power[k];
    }
    return (float)(sum / kHannEnbw);
}

size_t findPeaks(const float* power, size_t nBins, float binHz, float minHz, Peak* out, size_t k) {
    size_t found = 0;
    for (size_t i = 2; i + 1 < nBins; ++i) {
        if (i * binHz < minHz) continue;
        if (!(power[i] > power[i - 1] && power[i] >= power[i + 1])) continue;
        float a = powerToDb(power[i - 1]), b = powerToDb(power[i]), c = powerToDb(power[i + 1]);
        float denom = a - 2 * b + c;
        float d = denom != 0 ? 0.5f * (a - c) / denom : 0;   // -0.5..0.5 bins
        Peak p = { (i + d) * binHz, b - 0.25f * (a - c) * d };
        // Insert into the sorted top-k list.
        size_t pos = found;
        while (pos > 0 && out[pos - 1].dbfs < p.dbfs) {
            if (pos < k) out[pos] = out[pos - 1];
            --pos;
        }
        if (pos < k) {
            out[pos] = p;
            if (found < k) ++found;
        }
    }
    return found;
}

}  // namespace dsp
