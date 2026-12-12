#include "selftest.h"
#include <Arduino.h>
#include "hal/board.h"
#include "drivers/bus/i2c_bus.h"
#include "drivers/imu/imu.h"
#include "drivers/power/power.h"
#include "drivers/mic/mic.h"
#include "dsp/dsp.h"

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

// FFT check: the accelerated path against the portable one on a fixed test signal
// (three tones plus deterministic noise). Reports the worst error relative to the
// spectrum peak, in dB, and the time per FFT for each path.
static void dspCheck(JsonObject o) {
    o["fft_backend"] = dsp::fftBackend();
    JsonArray arr = o["fft"].to<JsonArray>();
    for (size_t n : {256u, 512u, 1024u, 2048u}) {
        float* x = (float*)heap_caps_aligned_alloc(16, n * sizeof(float), MALLOC_CAP_8BIT);
        float* y = (float*)heap_caps_aligned_alloc(16, n * sizeof(float), MALLOC_CAP_8BIT);
        float* pf = (float*)malloc(n * sizeof(float));
        float* pr = (float*)malloc(n * sizeof(float));
        float* sig = (float*)malloc(n * sizeof(float));
        if (!x || !y || !pf || !pr || !sig) {
            heap_caps_aligned_free(x); heap_caps_aligned_free(y); free(pf); free(pr); free(sig);
            JsonObject e = arr.add<JsonObject>();
            e["n"] = n;
            e["error"] = "no memory";
            continue;
        }
        uint32_t seed = 12345;
        for (size_t i = 0; i < n; ++i) {   // generated once; each repetition copies it
            seed = seed * 1664525u + 1013904223u;
            float noise = ((seed >> 9) / 8388608.0f - 0.5f) * 1e-3f;
            float t = (float)i / n;
            sig[i] = 0.5f * sinf(2 * (float)M_PI * fmodf(37.0f * t, 1.0f)) +
                     0.1f * sinf(2 * (float)M_PI * fmodf((n / 4.0f + 0.3f) * t, 1.0f)) +
                     0.01f * cosf(2 * (float)M_PI * fmodf((n / 2.0f - 5) * t, 1.0f)) + noise;
        }
        auto fill = [&](float* d) { memcpy(d, sig, n * sizeof(float)); };
        const int reps = 20;
        int64_t t0 = esp_timer_get_time();
        for (int r = 0; r < reps; ++r) { fill(x); dsp::realFftPower(x, pf, n, true); }
        int64_t tf = esp_timer_get_time() - t0;
        t0 = esp_timer_get_time();
        for (int r = 0; r < reps; ++r) { fill(y); dsp::realFftPower(y, pr, n, false); }
        int64_t tr = esp_timer_get_time() - t0;
        t0 = esp_timer_get_time();
        for (int r = 0; r < reps; ++r) fill(y);
        int64_t tfill = esp_timer_get_time() - t0;
        float peak = 0, err = 0;
        for (size_t k = 0; k <= n / 2; ++k) peak = fmaxf(peak, pr[k]);
        for (size_t k = 0; k <= n / 2; ++k) err = fmaxf(err, fabsf(sqrtf(pf[k]) - sqrtf(pr[k])));
        JsonObject e = arr.add<JsonObject>();
        e["n"] = n;
        e["fast_us"] = (float)(tf - tfill) / reps;
        e["portable_us"] = (float)(tr - tfill) / reps;
        e["max_err_db"] = err > 0 ? roundf(200.0f * log10f(err / sqrtf(peak))) / 10.0f : -200.0f;
        heap_caps_aligned_free(x); heap_caps_aligned_free(y); free(pf); free(pr); free(sig);
        vTaskDelay(1);   // let the idle task run (task watchdog)
    }
}

void runSelftest(Board& b, JsonObject out) {
    dspCheck(out["dsp"].to<JsonObject>());
    if (I2cBus* bus = b.i2c()) {
        JsonArray found = out["i2c"].to<JsonArray>();
        bus->scan([&](uint8_t a) {
            char s[6];
            snprintf(s, sizeof s, "0x%02X", a);
            found.add(s);
        });
    }
    JsonObject imu = out["imu"].to<JsonObject>();
    if (Imu* i = b.imu()) {
        imu["ok"] = true;
        imu["chip"] = i->name();
        imu["who_am_i"] = i->whoAmI();
    } else {
        imu["ok"] = false;
    }
    JsonObject pw = out["power"].to<JsonObject>();
    pw["ok"] = b.power() != nullptr;
    if (Power* p = b.power()) pw["chip"] = p->name();

    JsonObject mic = out["mic"].to<JsonObject>();
    mic["ok"] = b.mic() != nullptr;
    if (Mic* m = b.mic()) mic["chip"] = m->name();
}
