#include "status_screen.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>

#include "hal/board.h"
#include "drivers/display/display.h"
#include "acq/audio_acquisition.h"
#include "capture/capture_engine.h"
#include "proto/session.h"
#include "proto/transport.h"
#include "dsp/dsp.h"
#include "drivers/imu/imu.h"
#include "drivers/imu/imu_lease.h"
#include "version.h"

namespace {

// Palette
constexpr uint16_t BG         = rgb565(0, 0, 0);
constexpr uint16_t HEADER_BG  = rgb565(16, 28, 48);
constexpr uint16_t WHITE      = rgb565(255, 255, 255);
constexpr uint16_t GREY       = rgb565(130, 130, 130);
constexpr uint16_t DIM        = rgb565(45, 45, 45);
constexpr uint16_t GREEN      = rgb565(40, 220, 90);
constexpr uint16_t GREEN_DIM  = rgb565(8, 45, 18);
constexpr uint16_t YELLOW     = rgb565(240, 200, 30);
constexpr uint16_t YELLOW_DIM = rgb565(48, 40, 6);
constexpr uint16_t RED        = rgb565(240, 50, 40);
constexpr uint16_t RED_DIM    = rgb565(50, 10, 8);
constexpr uint16_t CYAN       = rgb565(60, 200, 255);
constexpr uint16_t BAR        = rgb565(40, 150, 255);
constexpr uint16_t STYLE_BG[] = {rgb565(25, 70, 160), rgb565(10, 120, 50), rgb565(190, 130, 0), rgb565(200, 30, 30)};

// Layout (landscape 240x135)
constexpr int W = 240;
constexpr int VIEW_Y = 20, VIEW_H = 72;                 // region owned by the current view
constexpr int METER_X = 4, METER_Y = 46, METER_W = 232, METER_H = 26;
constexpr int SPEC_Y = 43, SPEC_H = 38, BAR_PITCH = 5, BAR_W = 4;
constexpr int BAND_Y = 94, BAND_H = 20;
constexpr int FOOTER_Y = 122;

constexpr float DB_MIN = -80.0f, DB_MAX = 0.0f;         // level meter range
constexpr float SPEC_DB_LO = -100.0f, SPEC_DB_HI = -20.0f;
constexpr float SPEC_FMIN = 50.0f;
constexpr float PEAK_SHOW_DB = -75.0f;                  // quieter peaks read "---"
constexpr float RELEASE_DB_PER_S = 30.0f;
constexpr uint32_t HOLD_MS = 1500;
constexpr uint32_t LINK_ACTIVE_MS = 3000;
constexpr uint32_t FLASH_MS = 120;

// Motion view
constexpr int BUB_CX = 38, BUB_CY = 57, BUB_R = 33, BALL_R = 4;
constexpr int MBAR_LX = 82, MBAR_X = 98, MBAR_W = 74, MBAR_H = 12, MVAL_X = 176;
constexpr int MROW_Y[3] = {24, 41, 58};
constexpr int MLINE_Y = 80;
constexpr float MBAR_G = 2.0f;                          // bar full scale, +-g
constexpr float LEVEL_DEG = 2.0f;                       // ball turns green when this flat
// Board axes -> screen axes for the tilt ball (landscape, rotation 1). The ball rolls
// downhill: it moves against the horizontal part of the measured (upward) reaction.
struct AxisMap { uint8_t axis; int8_t sign; };
constexpr AxisMap TILT_SCREEN_X = {1, -1};
constexpr AxisMap TILT_SCREEN_Y = {0, -1};

// Vibration view
constexpr float VIB_DB_LO = -90.0f, VIB_DB_HI = -10.0f;   // dB re 1 g (sine peak^2)
constexpr float VIB_PEAK_MIN_HZ = 5.0f;
constexpr float VIB_PEAK_SHOW_DB = -60.0f;               // 1 mg; quieter reads "---"
// A still device's tallest bin is sensor noise, a different bin every frame, and it sits right
// at VIB_PEAK_SHOW_DB. So a peak must also stand this far above the median bin to be shown,
// and once shown it stays until it falls below the lower figures.
constexpr float VIB_PEAK_SNR_ON_DB = 10.0f, VIB_PEAK_SNR_OFF_DB = 7.0f;
constexpr float VIB_PEAK_HIDE_DB = VIB_PEAK_SHOW_DB - 3.0f;
constexpr float VIB_VEL_LO_HZ = 10.0f, VIB_VEL_HI_HZ = 1000.0f;

const char* const kViewNames[] = {"level", "spectrum", "motion", "vibration"};

int dbToX(float db) {
    if (db < DB_MIN) db = DB_MIN;
    if (db > DB_MAX) db = DB_MAX;
    return (int)((db - DB_MIN) / (DB_MAX - DB_MIN) * METER_W + 0.5f);
}

int freqToX(float f, float fmax) {
    if (f <= SPEC_FMIN) return 0;
    return (int)(logf(f / SPEC_FMIN) / logf(fmax / SPEC_FMIN) * W + 0.5f);
}

float barEdgeHz(int i, int bars, float fmax) {
    return SPEC_FMIN * powf(fmax / SPEC_FMIN, (float)i / bars);
}

int vibDbToBarH(float db) {
    float t = (db - VIB_DB_LO) / (VIB_DB_HI - VIB_DB_LO);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return (int)(t * SPEC_H + 0.5f);
}

void plot(Display& d, int x, int y, uint16_t c) { d.fillRect(x, y, 1, 1, c); }

void drawCircle(Display& d, int cx, int cy, int r, uint16_t c) {
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        plot(d, cx + x, cy + y, c); plot(d, cx - x, cy + y, c);
        plot(d, cx + x, cy - y, c); plot(d, cx - x, cy - y, c);
        plot(d, cx + y, cy + x, c); plot(d, cx - y, cy + x, c);
        plot(d, cx + y, cy - x, c); plot(d, cx - y, cy - x, c);
        ++y;
        if (err < 0) err += 2 * y + 1;
        else { --x; err += 2 * (y - x) + 1; }
    }
}

void fillCircle(Display& d, int cx, int cy, int r, uint16_t c) {
    for (int dy = -r; dy <= r; ++dy) {
        int dx = (int)sqrtf((float)(r * r - dy * dy));
        d.fillRect(cx - dx, cy + dy, 2 * dx + 1, 1, c);
    }
}

// Bubble-level art: outer ring = 90 deg, inner ring = 30 deg tilt, crosshair.
void drawBubbleArt(Display& d) {
    d.fillRect(BUB_CX - BUB_R, BUB_CY, 2 * BUB_R + 1, 1, DIM);
    d.fillRect(BUB_CX, BUB_CY - BUB_R, 1, 2 * BUB_R + 1, DIM);
    drawCircle(d, BUB_CX, BUB_CY, BUB_R / 2, DIM);
    drawCircle(d, BUB_CX, BUB_CY, BUB_R, GREY);
}

int dbToBarH(float db) {
    float t = (db - SPEC_DB_LO) / (SPEC_DB_HI - SPEC_DB_LO);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return (int)(t * SPEC_H + 0.5f);
}

uint8_t styleCode(const char* s) {
    if (!s) return 0;
    if (!strcmp(s, "ok")) return 1;
    if (!strcmp(s, "warn")) return 2;
    if (!strcmp(s, "error")) return 3;
    return 0;
}

}  // namespace

// ---- UiOutput (any task) ----------------------------------------------------

void StatusScreen::setScreenConfig(uint8_t brightnessPct, uint32_t timeoutS) {
    if (brightnessPct < 1) brightnessPct = 1;
    if (brightnessPct > 100) brightnessPct = 100;
    brightness_ = brightnessPct;
    timeoutS_ = timeoutS;
    wake();
}

void StatusScreen::setScreenOn(bool on) {
    portENTER_CRITICAL(&scrMux_);
    wantOn_ = on;
    if (on) lastActivityMs_ = millis();
    portEXIT_CRITICAL(&scrMux_);
}

void StatusScreen::showText(const char* text, uint32_t ms, const char* style) {
    if (text && text[0]) wake();   // a message on a dark screen would go unseen
    portENTER_CRITICAL(&msgMux_);
    strlcpy(pendingText_, text ? text : "", sizeof pendingText_);
    pendingMs_ = ms;
    pendingStyle_ = styleCode(style);
    pendingSeq_ = pendingSeq_ + 1;
    portEXIT_CRITICAL(&msgMux_);
}

StatusScreen::StatusScreen(Display& d, const StatusSources& src) : d_(d), src_(src) {
    for (uint8_t v = 0; v < kViewCount; ++v)
        if (viewAvailable(v)) avail_[availCount_++] = v;
    view_ = availCount_ ? avail_[0] : kLevel;
}

bool StatusScreen::viewAvailable(uint8_t v) const {
    switch (v) {
        case kLevel:
        case kSpectrum: return src_.audio != nullptr;
        case kMotion: return src_.imu != nullptr;
        case kVibration: return src_.imu && src_.imuLease && src_.imu->streamRates();
        default: return false;
    }
}

bool StatusScreen::setView(const char* name) {
    for (size_t i = 0; i < availCount_; ++i) {
        if (name && !strcmp(name, kViewNames[avail_[i]])) {
            view_ = avail_[i];
            wake();
            return true;
        }
    }
    return false;
}

const char* StatusScreen::viewName() const { return kViewNames[view_ < kViewCount ? view_ : 0]; }

const char* StatusScreen::viewNameAt(size_t i) const { return i < availCount_ ? kViewNames[avail_[i]] : ""; }

// ---- UI task ----------------------------------------------------------------

void StatusScreen::start(int core, uint32_t framePeriodMs) {
    periodMs_ = framePeriodMs;
    for (size_t i = 0; i < kFftN; ++i) hann_[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / kFftN);
    for (int i = 0; i < kBars; ++i) barDb_[i] = capDb_[i] = -200;
    memset(smooth_, 0, sizeof smooth_);
    memset(vibSmooth_, 0, sizeof vibSmooth_);
    xTaskCreatePinnedToCore(taskEntry, "ui", 6144, this, 1, nullptr, core);
}

void StatusScreen::taskEntry(void* self) { static_cast<StatusScreen*>(self)->run(); }

void StatusScreen::run() {
    drawChrome();
    wake();
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        uint32_t now = millis();
        takeMessage(now);
        if (!updateScreenPower(now)) {   // off: no drawing, no IMU streaming; buttons still polled
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(periodMs_));
            continue;
        }
        if (src_.power && (int32_t)(now - nextPwrMs_) >= 0) {
            pwrOk_ = src_.power->read(pwr_);
            nextPwrMs_ = now + 2000;
        }
        const uint8_t view = view_;
        if (view != kVibration && vibState_ != kVibOff) vibStop();
        updateLevel(now);
        if (view == kSpectrum) updateSpectrum();
        else if (view == kMotion) updateMotion();
        else if (view == kVibration) updateVibration();

        d_.startWrite();
        if (shownView_ != view || (view == kSpectrum && src_.audio && specRate_ != src_.audio->rateHz())) {
            shownView_ = view;
            drawViewStatic();
        }
        drawHeader(now);
        switch (shownView_) {
            case kLevel: drawLevel(); break;
            case kSpectrum: drawSpectrum(); break;
            case kMotion: drawMotion(); break;
            case kVibration: drawVibration(); break;
        }
        drawBand(now);
        drawFooter(now);
        d_.endWrite();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(periodMs_));
    }
}

void StatusScreen::wake() {
    portENTER_CRITICAL(&scrMux_);
    wantOn_ = true;
    lastActivityMs_ = millis();
    portEXIT_CRITICAL(&scrMux_);
}

void StatusScreen::buttonPressed(int8_t idx) {
    portENTER_CRITICAL(&scrMux_);
    lastActivityMs_ = millis();
    if (asleep_ || !wantOn_) wantOn_ = true;   // a press on a dark screen only wakes it
    else if (idx == 0) frontPresses_ = frontPresses_ + 1;
    portEXIT_CRITICAL(&scrMux_);
}

bool StatusScreen::updateScreenPower(uint32_t) {
    bool goDark = false, goLit = false;
    portENTER_CRITICAL(&scrMux_);
    const uint32_t to = timeoutS_;
    // Latch the timeout (clearing wantOn_), so the idle clock wrapping can't relight it.
    // Clock read under the lock: lastActivityMs_ may be newer than the frame's `now`.
    if (wantOn_ && to && millis() - lastActivityMs_ >= to * 1000u) wantOn_ = false;
    if (!wantOn_ && !asleep_) { asleep_ = true; goDark = true; }
    else if (wantOn_ && asleep_) { asleep_ = false; goLit = true; }
    const bool lit = !asleep_;
    portEXIT_CRITICAL(&scrMux_);

    if (goDark) {
        if (vibState_ != kVibOff) vibStop();
        d_.setBrightness(0);
        appliedBright_ = 0;
    }
    if (!lit) {
        seenFront_ = frontPresses_;   // presses while dark were wake-only
        return false;
    }
    if (goLit) {                       // coming back: repaint everything
        drawChrome();
        shownView_ = 0xFF;
        bandMode_ = -1;
    }
    if (appliedBright_ != brightness_) {
        appliedBright_ = brightness_;
        d_.setBrightness(appliedBright_);
    }
    // Front-button presses: each cycles to the next view.
    uint32_t n = frontPresses_ - seenFront_;
    seenFront_ += n;
    while (n-- && availCount_) {
        size_t i = 0;
        while (i < availCount_ && avail_[i] != view_) ++i;
        view_ = avail_[(i + 1) % availCount_];
    }
    return true;
}

void StatusScreen::takeMessage(uint32_t now) {
    if (pendingSeq_ != takenSeq_) {
        portENTER_CRITICAL(&msgMux_);
        takenSeq_ = pendingSeq_;
        memcpy(msgText_, pendingText_, sizeof msgText_);
        msgStyle_ = pendingStyle_;
        msgForever_ = pendingMs_ == 0;
        msgUntilMs_ = now + pendingMs_;
        portEXIT_CRITICAL(&msgMux_);
        bandMode_ = -1;   // force a redraw
    }
    if (msgText_[0] && !msgForever_ && (int32_t)(now - msgUntilMs_) >= 0) msgText_[0] = 0;
}

void StatusScreen::drawChrome() {
    d_.startWrite();
    d_.fillScreen(BG);
    d_.fillRect(0, 0, W, 20, HEADER_BG);
    d_.drawText(4, 2, "SENSORIUM", WHITE, HEADER_BG, 2);
    d_.drawText(116, 8, "v" FW_VERSION, GREY, HEADER_BG, 1);
    d_.fillRect(0, 116, W, 1, DIM);
    d_.endWrite();
}

void StatusScreen::drawViewStatic() {
    d_.fillRect(0, VIEW_Y, W, VIEW_H, BG);
    if (shownView_ == kMotion) return drawMotionStatic();
    if (shownView_ == kVibration) return drawVibrationStatic();
    if (shownView_ == kLevel) {
        // Meter scale: ticks and labels every 20 dB.
        for (int db = -80; db <= 0; db += 20) {
            int x = METER_X + dbToX((float)db);
            if (x > METER_X + METER_W - 1) x = METER_X + METER_W - 1;
            d_.fillRect(x, METER_Y + METER_H + 2, 1, 4, GREY);
            char lbl[6];
            snprintf(lbl, sizeof lbl, "%d", db);
            int lw = Display::textWidth(strlen(lbl), 1);
            int lx = x - lw / 2;
            if (lx < 0) lx = 0;
            if (lx + lw > W) lx = W - lw;
            d_.drawText(lx, METER_Y + METER_H + 8, lbl, GREY, BG, 1);
        }
        return;
    }
    // Spectrum: log-frequency axis labels, Nyquist at the right edge.
    specRate_ = src_.audio ? src_.audio->rateHz() : 0;
    if (!specRate_) return;
    const float fmax = specRate_ / 2.0f;
    char lbl[16];
    snprintf(lbl, sizeof lbl, "%gk", roundf(fmax / 100.0f) / 10.0f);
    int rightW = Display::textWidth(strlen(lbl), 1);
    d_.drawText(W - rightW, SPEC_Y + SPEC_H + 2, lbl, GREY, BG, 1);
    int lastRight = -100;
    const float marks[] = {100, 200, 500, 1000, 2000, 5000, 10000, 20000};
    for (float f : marks) {
        if (f >= fmax) break;
        if (f >= 1000) snprintf(lbl, sizeof lbl, "%dk", (int)(f / 1000));
        else snprintf(lbl, sizeof lbl, "%d", (int)f);
        int lw = Display::textWidth(strlen(lbl), 1);
        int lx = freqToX(f, fmax) - lw / 2;
        if (lx < lastRight + 6 || lx + lw > W - rightW - 6) continue;   // keep labels apart
        d_.drawText(lx, SPEC_Y + SPEC_H + 2, lbl, GREY, BG, 1);
        lastRight = lx + lw;
    }
}

void StatusScreen::updateLevel(uint32_t now) {
    float rmsDb = -120, pkDb = -120;
    haveAudio_ = false;
    if (src_.audio && src_.audio->running()) {
        uint32_t rate = src_.audio->rateHz();
        size_t n = rate / (1000 / periodMs_);          // one frame's worth of audio
        if (n > kFftN) n = kFftN;
        uint64_t head = src_.audio->head();
        if (n > 0 && head >= n && src_.audio->ring().read(head - n, win_, n)) {
            double acc = 0;
            int peak = 0;
            for (size_t i = 0; i < n; ++i) {
                int v = win_[i];
                acc += (double)v * v;
                if (abs(v) > peak) peak = abs(v);
            }
            float rms = sqrtf((float)(acc / n));
            rmsDb = rms > 0 ? 20.0f * log10f(rms / 32768.0f) : -120;
            pkDb = peak > 0 ? 20.0f * log10f(peak / 32768.0f) : -120;
            haveAudio_ = true;
        }
    }
    // Fast attack, steady release; peak tick holds, then falls.
    float fall = RELEASE_DB_PER_S * periodMs_ / 1000.0f;
    levelDb_ = rmsDb > levelDb_ - fall ? rmsDb : levelDb_ - fall;
    if (pkDb >= holdDb_) {
        holdDb_ = pkDb;
        holdUntilMs_ = now + HOLD_MS;
    } else if ((int32_t)(now - holdUntilMs_) > 0) {
        holdDb_ -= fall;
    }
}

void StatusScreen::updateSpectrum() {
    haveSpectrum_ = false;
    if (!src_.audio || !src_.audio->running()) return;
    const uint32_t rate = src_.audio->rateHz();
    uint64_t head = src_.audio->head();
    if (head < kFftN || !src_.audio->ring().read(head - kFftN, win_, kFftN)) return;

    // Hann-windowed FFT, DC removed. Power normalized like dsp::welchPower: a sine of
    // amplitude A (fraction of full scale) gives A^2 in its peak bin.
    float mean = 0;
    for (size_t i = 0; i < kFftN; ++i) mean += win_[i];
    mean /= kFftN;
    for (size_t i = 0; i < kFftN; ++i) {
        re_[i] = (win_[i] - mean) * (1.0f / 32768.0f) * hann_[i];
    }
    dsp::realFftPower(re_, im_, kFftN);
    const size_t nb = kFftN / 2 + 1;
    const float norm = 16.0f / ((float)kFftN * kFftN);
    for (size_t k = 0; k < nb; ++k) {
        // norm includes the single-sided x4 (x2 amplitude); DC and Nyquist have no mirror bin.
        float p = im_[k] * (k == 0 || k == nb - 1 ? norm * 0.25f : norm);
        re_[k] = p;                                   // reuse re_ as this frame's power
        smooth_[k] = 0.6f * smooth_[k] + 0.4f * p;    // steadier for the peak readout
    }

    const float binHz = (float)rate / kFftN;
    const float fmax = rate / 2.0f;
    const float fall = RELEASE_DB_PER_S * periodMs_ / 1000.0f;
    for (int b = 0; b < kBars; ++b) {
        size_t k0 = (size_t)(barEdgeHz(b, kBars, fmax) / binHz + 0.5f);
        size_t k1 = (size_t)(barEdgeHz(b + 1, kBars, fmax) / binHz + 0.5f);
        if (k0 >= nb) k0 = nb - 1;
        if (k1 <= k0) k1 = k0 + 1;
        if (k1 > nb) k1 = nb;
        float p = 0;
        for (size_t k = k0; k < k1; ++k) if (re_[k] > p) p = re_[k];
        float db = dsp::powerToDb(p);
        barDb_[b] = db > barDb_[b] - fall ? db : barDb_[b] - fall;
        capDb_[b] = barDb_[b] > capDb_[b] - fall / 3 ? barDb_[b] : capDb_[b] - fall / 3;
    }

    dsp::Peak pk;
    peakBar_ = -1;
    peakDb_ = -120;
    if (dsp::findPeaks(smooth_, nb, binHz, SPEC_FMIN, &pk, 1) == 1) {
        peakHz_ = pk.freqHz;
        peakDb_ = pk.dbfs;
        if (peakDb_ >= PEAK_SHOW_DB) {
            peakBar_ = (int)(logf(peakHz_ / SPEC_FMIN) / logf(fmax / SPEC_FMIN) * kBars);
            if (peakBar_ < 0) peakBar_ = 0;
            if (peakBar_ >= kBars) peakBar_ = kBars - 1;
        }
    }
    haveSpectrum_ = true;
}

void StatusScreen::drawHeader(uint32_t now) {
    // One pill per link, right-aligned: white flash on each request, green while requests
    // keep coming, blue when a peer is connected but quiet (BLE), grey when idle.
    constexpr int PW = 34, PH = 14, PY = 3, GAP = 2;
    int x = W - 4 - src_.linkCount * (PW + GAP) + GAP;
    for (int i = 0; i < src_.linkCount; ++i, x += PW + GAP) {
        const StatusLink& l = src_.links[i];
        uint16_t pill = DIM, text = GREY;
        uint32_t reqs = l.session->requestCount();
        if (reqs != lastReqCount_[i]) {
            lastReqCount_[i] = reqs;
            flashUntilMs_[i] = now + FLASH_MS;
        }
        bool active = reqs > 0 && now - l.session->lastRequestMs() < LINK_ACTIVE_MS;
        bool peer = l.transport->reportsConnection() && l.transport->connected();
        if ((int32_t)(flashUntilMs_[i] - now) > 0) { pill = WHITE; text = BG; }
        else if (active) { pill = GREEN; text = BG; }
        else if (peer) { pill = BAR; text = WHITE; }
        d_.fillRect(x, PY, PW, PH, pill);
        int tw = Display::textWidth(strlen(l.label), 1);
        d_.drawText(x + (PW - tw) / 2, PY + 3, l.label, text, pill, 1);
    }
}

void StatusScreen::drawLevel() {
    char buf[24];
    if (src_.audio) {
        snprintf(buf, sizeof buf, "MIC %5.1fkHz", src_.audio->rateHz() / 1000.0f);
        d_.drawText(4, 30, buf, GREY, BG, 1);
    }
    if (haveAudio_) snprintf(buf, sizeof buf, "%6.1f dB", levelDb_);
    else snprintf(buf, sizeof buf, "   --- dB");
    d_.drawText(W - 4 - Display::textWidth(9, 2), 24, buf, WHITE, BG, 2);

    // Three zones, each lit up to the current level and dim beyond it.
    const int fill = haveAudio_ ? dbToX(levelDb_) : 0;
    struct Zone { float from, to; uint16_t on, off; };
    const Zone zones[] = {{-80, -20, GREEN, GREEN_DIM}, {-20, -6, YELLOW, YELLOW_DIM}, {-6, 0, RED, RED_DIM}};
    for (const Zone& z : zones) {
        int a = dbToX(z.from), b = dbToX(z.to);
        int lit = fill < a ? a : (fill > b ? b : fill);
        d_.fillRect(METER_X + a, METER_Y, lit - a, METER_H, z.on);
        d_.fillRect(METER_X + lit, METER_Y, b - lit, METER_H, z.off);
    }
    if (haveAudio_ && holdDb_ > DB_MIN) {
        int x = dbToX(holdDb_);
        if (x > METER_W - 2) x = METER_W - 2;
        d_.fillRect(METER_X + x, METER_Y, 2, METER_H, WHITE);
    }
}

void StatusScreen::drawSpectrum() {
    char buf[16];
    // Dominant frequency readout.
    if (haveSpectrum_ && peakBar_ >= 0) {
        if (peakHz_ < 10000) snprintf(buf, sizeof buf, "%5.0f Hz", peakHz_);
        else snprintf(buf, sizeof buf, "%5.2fkHz", peakHz_ / 1000.0f);
        d_.drawText(4, 24, buf, YELLOW, BG, 2);
        snprintf(buf, sizeof buf, "%6.1fdB", peakDb_);
    } else {
        d_.drawText(4, 24, "  --- Hz", GREY, BG, 2);
        snprintf(buf, sizeof buf, "%8s", "");
    }
    d_.drawText(W - 4 - Display::textWidth(8, 2), 24, buf, WHITE, BG, 2);

    for (int b = 0; b < kBars; ++b) {
        const int x = b * BAR_PITCH;
        const int h = haveSpectrum_ ? dbToBarH(barDb_[b]) : 0;
        const int top = SPEC_Y + SPEC_H - h;
        d_.fillRect(x, SPEC_Y, BAR_W, SPEC_H - h, BG);
        d_.fillRect(x, top, BAR_W, h, b == peakBar_ ? YELLOW : BAR);
        if (haveSpectrum_) {
            int ch = dbToBarH(capDb_[b]);
            if (ch > h && ch > 0) d_.fillRect(x, SPEC_Y + SPEC_H - ch, BAR_W, 1, WHITE);
        }
    }
}

void StatusScreen::drawBand(uint32_t now) {
    const int mode = msgText_[0] ? 1 : 0;
    if (mode == 1) {
        if (bandMode_ == 1) return;                    // message already on screen
        bandMode_ = 1;
        const uint16_t bg = STYLE_BG[msgStyle_ & 3];
        d_.fillRect(0, BAND_Y, W, BAND_H, bg);
        size_t len = strlen(msgText_);
        if (len <= 20) {
            d_.drawText((W - Display::textWidth(len, 2)) / 2, BAND_Y + 2, msgText_, WHITE, bg, 2);
        } else {
            // Two lines of the small font, broken at a space where possible.
            size_t cut = len > 40 ? 40 : len;
            if (len > 40) {
                for (size_t i = 40; i > 20; --i) if (msgText_[i] == ' ') { cut = i; break; }
            }
            char line[41];
            memcpy(line, msgText_, cut);
            line[cut] = 0;
            d_.drawText(2, BAND_Y + 1, line, WHITE, bg, 1);
            const char* rest = msgText_ + cut;
            while (*rest == ' ') ++rest;
            strlcpy(line, rest, sizeof line);
            d_.drawText(2, BAND_Y + 11, line, WHITE, bg, 1);
        }
        return;
    }

    if (bandMode_ != 0) {
        d_.fillRect(0, BAND_Y, W, BAND_H, BG);
        bandMode_ = 0;
    }
    const char* label;
    uint16_t fg, bg;
    char buf[20], padded[20];
    if (shownView_ == kMotion || shownView_ == kVibration) {
        bool host = src_.captures && src_.captures->busy();
        if (host) { label = " CAPTURE  "; fg = WHITE; bg = RED; }
        else if (shownView_ == kMotion) { label = " MOTION   "; fg = GREEN; bg = BG; }
        else if (vibState_ == kVibError) { label = " IMU ERROR"; fg = WHITE; bg = RED; }
        else { label = " VIBRATION"; fg = GREEN; bg = BG; }
        d_.drawText(0, BAND_Y + 2, label, fg, bg, 2);
        bool warn = false;
        if (shownView_ == kMotion) {
            if (haveMotion_) snprintf(buf, sizeof buf, "gyro %5.1fdps", mGyro_);
            else snprintf(buf, sizeof buf, "no data");
        } else if (vibOverflows_) {
            snprintf(buf, sizeof buf, "ovf %lu", (unsigned long)vibOverflows_);
            warn = true;
        } else if (haveVib_) {
            snprintf(buf, sizeof buf, "rms %6.4fg", vibRmsG_);
        } else {
            snprintf(buf, sizeof buf, "%s", vibState_ == kVibHost ? "host capture" : "");
        }
        snprintf(padded, sizeof padded, "%16s", buf);
        d_.drawText(W - 4 - Display::textWidth(16, 1), BAND_Y + 6, padded, warn ? RED : GREY, BG, 1);
        return;
    }
    if (!src_.audio) { label = " NO MIC   "; fg = WHITE; bg = RED; }
    else if (src_.captures && src_.captures->busy()) { label = " CAPTURE  "; fg = WHITE; bg = RED; }
    else if (src_.audio->running()) { label = " LISTENING"; fg = GREEN; bg = BG; }
    else { label = " STOPPED  "; fg = YELLOW; bg = BG; }
    d_.drawText(0, BAND_Y + 2, label, fg, bg, 2);

    uint32_t dropped = src_.audio ? src_.audio->dropped() : 0;
    uint32_t caps = src_.captures ? src_.captures->lastId() : 0;
    uint32_t reqs = 0;
    for (int i = 0; i < src_.linkCount; ++i) reqs += src_.links[i].session->requestCount();
    if (dropped) snprintf(buf, sizeof buf, "drop %lu", (unsigned long)dropped);
    else snprintf(buf, sizeof buf, "cap %lu  req %lu", (unsigned long)caps, (unsigned long)reqs);
    snprintf(padded, sizeof padded, "%16s", buf);
    d_.drawText(W - 4 - Display::textWidth(16, 1), BAND_Y + 6, padded, dropped ? RED : GREY, BG, 1);
}

void StatusScreen::drawFooter(uint32_t now) {
    char buf[24], padded[24];
    if (pwrOk_ && pwr_.batteryPresent) {
        snprintf(buf, sizeof buf, "BAT %.2fV %d%%%s", pwr_.batteryV, pwr_.percentEstimate,
                 pwr_.charging ? " CHG" : (pwr_.externalPower ? " USB" : ""));
    } else if (pwrOk_) {
        snprintf(buf, sizeof buf, "USB POWER");
    } else {
        snprintf(buf, sizeof buf, "BAT ?");
    }
    snprintf(padded, sizeof padded, "%-19s", buf);
    uint16_t batColor = (pwrOk_ && pwr_.batteryPresent && pwr_.percentEstimate < 15 && !pwr_.charging) ? RED : GREY;
    d_.drawText(4, FOOTER_Y, padded, batColor, BG, 1);

    uint32_t s = now / 1000;
    snprintf(buf, sizeof buf, "%lu:%02lu:%02lu", (unsigned long)(s / 3600),
             (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
    snprintf(padded, sizeof padded, "%9s", buf);
    d_.drawText(W - 16 - Display::textWidth(9, 1), FOOTER_Y, padded, GREY, BG, 1);

    // Heartbeat: proves the UI task (and so the scheduler) is alive.
    d_.fillRect(W - 10, FOOTER_Y + 1, 6, 6, (now / 500) % 2 ? CYAN : BG);
}

// ---- motion view ------------------------------------------------------------

void StatusScreen::updateMotion() {
    haveMotion_ = false;
    if (!src_.imu) return;
    // A host capture is draining the FIFO at up to 1600 Hz: leave the bus to it.
    if (src_.imuLease && src_.imuLease->holder() == ImuLease::kHost) return;
    ImuSample s;
    if (!src_.imu->read(s)) return;
    const float k = 0.5f;   // light smoothing so the numbers are readable
    mAx_ += k * (s.ax - mAx_);
    mAy_ += k * (s.ay - mAy_);
    mAz_ += k * (s.az - mAz_);
    mGyro_ = sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
    haveMotion_ = true;
}

void StatusScreen::drawMotionStatic() {
    dotX_ = dotY_ = -1;
    drawBubbleArt(d_);
    const char* names[3] = {"X", "Y", "Z"};
    for (int i = 0; i < 3; ++i) {
        const int y = MROW_Y[i];
        d_.drawText(MBAR_LX, y, names[i], GREY, BG, 2);
        // frame
        d_.fillRect(MBAR_X - 1, y - 1, MBAR_W + 2, 1, DIM);
        d_.fillRect(MBAR_X - 1, y + MBAR_H, MBAR_W + 2, 1, DIM);
        d_.fillRect(MBAR_X - 1, y - 1, 1, MBAR_H + 2, DIM);
        d_.fillRect(MBAR_X + MBAR_W, y - 1, 1, MBAR_H + 2, DIM);
    }
}

void StatusScreen::drawMotion() {
    char buf[24];
    const float a[3] = {mAx_, mAy_, mAz_};

    // Tilt ball.
    int bx = BUB_CX, by = BUB_CY;
    uint16_t ballColor = GREY;
    float tiltDeg = 0, mag = 0;
    if (haveMotion_) {
        mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        float hx = -TILT_SCREEN_X.sign * a[TILT_SCREEN_X.axis];
        float hy = -TILT_SCREEN_Y.sign * a[TILT_SCREEN_Y.axis];
        if (mag > 0.05f) { hx /= mag; hy /= mag; }
        float r = sqrtf(hx * hx + hy * hy);
        const float rmax = (float)(BUB_R - BALL_R - 1) / BUB_R;
        if (r > rmax) { hx *= rmax / r; hy *= rmax / r; }
        bx = BUB_CX + (int)lroundf(hx * BUB_R);
        by = BUB_CY + (int)lroundf(hy * BUB_R);
        float c = mag > 0.05f ? a[2] / mag : 1;
        if (c > 1) c = 1;
        if (c < -1) c = -1;
        tiltDeg = acosf(c) * 180.0f / (float)M_PI;
        ballColor = tiltDeg <= LEVEL_DEG ? GREEN : CYAN;
    }
    if (bx != dotX_ || by != dotY_) {
        if (dotX_ >= 0) fillCircle(d_, dotX_, dotY_, BALL_R, BG);
        drawBubbleArt(d_);
        dotX_ = bx;
        dotY_ = by;
    }
    fillCircle(d_, bx, by, BALL_R, ballColor);

    // X / Y / Z bars from the centre, +-MBAR_G.
    const uint16_t colors[3] = {RED, GREEN, BAR};
    const int mid = MBAR_X + MBAR_W / 2;
    for (int i = 0; i < 3; ++i) {
        const int y = MROW_Y[i];
        int lo = mid, hi = mid;
        if (haveMotion_) {
            float v = a[i] / MBAR_G;
            if (v > 1) v = 1;
            if (v < -1) v = -1;
            int px = mid + (int)lroundf(v * (MBAR_W / 2));
            if (px < mid) lo = px; else hi = px;
        }
        d_.fillRect(MBAR_X, y, lo - MBAR_X, MBAR_H, BG);
        d_.fillRect(lo, y, hi - lo, MBAR_H, colors[i]);
        d_.fillRect(hi, y, MBAR_X + MBAR_W - hi, MBAR_H, BG);
        d_.fillRect(mid, y, 1, MBAR_H, WHITE);
        if (haveMotion_) snprintf(buf, sizeof buf, "%+5.2f", a[i]);
        else snprintf(buf, sizeof buf, "  ---");
        d_.drawText(MVAL_X, y - 2, buf, WHITE, BG, 2);
    }

    char line[24];
    if (haveMotion_) snprintf(buf, sizeof buf, "|a| %4.2fg  tilt %3.0f", mag, tiltDeg);
    else snprintf(buf, sizeof buf, "imu busy");
    snprintf(line, sizeof line, "%-19s", buf);
    d_.drawText(MBAR_LX, MLINE_Y, line, GREY, BG, 1);
}

// ---- vibration view ---------------------------------------------------------

void StatusScreen::vibStart() {
    if (!src_.imu || !src_.imuLease) { vibState_ = kVibError; return; }
    if (!src_.imuLease->tryTake(ImuLease::kUi)) { vibState_ = kVibHost; return; }
    if (!src_.imu->streamStart(kVibRate, false)) {
        src_.imuLease->give();
        vibState_ = kVibError;
        return;
    }
    vibLsbPerG_ = src_.imu->accelLsbPerG();
    vibPos_ = vibFill_ = 0;
    vibOverflows_ = 0;
    haveVib_ = false;
    memset(vibSmooth_, 0, sizeof vibSmooth_);
    for (int i = 0; i < kBars; ++i) barDb_[i] = capDb_[i] = -200;
    vibState_ = kVibRunning;
}

void StatusScreen::vibStop() {
    if (vibState_ == kVibRunning) {
        src_.imu->streamStop();
        src_.imuLease->give();
    }
    vibState_ = kVibOff;
    haveVib_ = false;
}

void StatusScreen::updateVibration() {
    if (vibState_ == kVibRunning && src_.imuLease->wanted()) {   // a host capture is waiting
        vibStop();
        vibState_ = kVibHost;
        return;
    }
    if (vibState_ != kVibRunning) {
        static uint32_t lastTry = 0;
        uint32_t now = millis();
        if (vibState_ == kVibError && now - lastTry < 1000) return;
        lastTry = now;
        vibStart();
        if (vibState_ != kVibRunning) { haveVib_ = false; return; }
    }

    // Drain the FIFO into the per-axis ring.
    int16_t buf[64 * 3];
    for (int guard = 0; guard < 16; ++guard) {
        int n = src_.imu->streamRead(buf, 64);
        if (n < 0) { vibStop(); vibState_ = kVibError; return; }
        for (int i = 0; i < n; ++i) {
            for (int a = 0; a < 3; ++a) vibRing_[a][vibPos_] = buf[i * 3 + a];
            vibPos_ = (vibPos_ + 1) % kFftN;
            if (vibFill_ < kFftN) ++vibFill_;
        }
        if (n < 64) break;
    }
    vibOverflows_ = src_.imu->streamOverflows();
    vibLsbPerG_ = src_.imu->accelLsbPerG();   // the host may change the range meanwhile
    if (vibFill_ < kFftN) return;

    // Per-axis Hann FFT (mean removed), powers summed: the vector spectrum in g^2, scaled
    // like dsp::welchPower so a sine of amplitude A g reads A^2 in its peak bin.
    const size_t nb = kFftN / 2 + 1;
    const float norm = 16.0f / ((float)kFftN * kFftN);
    const float scale = 1.0f / vibLsbPerG_;
    static float pw[kFftN / 2 + 1];
    memset(pw, 0, sizeof pw);
    float varSum = 0;
    for (int a = 0; a < 3; ++a) {
        float mean = 0;
        for (size_t i = 0; i < kFftN; ++i) mean += vibRing_[a][i];
        mean /= kFftN;
        float var = 0;
        for (size_t i = 0; i < kFftN; ++i) {
            float v = (vibRing_[a][(vibPos_ + i) % kFftN] - mean) * scale;   // oldest first
            var += v * v;
            re_[i] = v * hann_[i];
        }
        varSum += var / kFftN;
        dsp::realFftPower(re_, im_, kFftN);
        for (size_t k = 0; k < nb; ++k) pw[k] += im_[k] * (k == 0 || k == nb - 1 ? norm * 0.25f : norm);
    }
    vibRmsG_ = sqrtf(varSum);
    const bool first = !haveVib_;
    for (size_t k = 0; k < nb; ++k) vibSmooth_[k] = first ? pw[k] : 0.7f * vibSmooth_[k] + 0.3f * pw[k];

    // Bars: linear 0..Nyquist (harmonics line up evenly), max power per bar.
    const float binHz = (float)kVibRate / kFftN;
    const float fmax = kVibRate / 2.0f;
    const float fall = RELEASE_DB_PER_S * periodMs_ / 1000.0f;
    for (int b = 0; b < kBars; ++b) {
        size_t k0 = 1 + (size_t)b * (nb - 1) / kBars;
        size_t k1 = 1 + (size_t)(b + 1) * (nb - 1) / kBars;
        if (k1 > nb) k1 = nb;
        float p = 0;
        for (size_t k = k0; k < k1; ++k) if (pw[k] > p) p = pw[k];
        float db = dsp::powerToDb(p);
        barDb_[b] = db > barDb_[b] - fall ? db : barDb_[b] - fall;
        capDb_[b] = barDb_[b] > capDb_[b] - fall / 3 ? barDb_[b] : capDb_[b] - fall / 3;
    }

    dsp::Peak pk;
    vibPeakBar_ = -1;
    vibPeakDb_ = -120;
    bool show = false;
    if (dsp::findPeaks(vibSmooth_, nb, binHz, VIB_PEAK_MIN_HZ, &pk, 1) == 1) {
        vibPeakHz_ = pk.freqHz;
        vibPeakDb_ = pk.dbfs;
        static float sorted[kFftN / 2 + 1];
        memcpy(sorted, vibSmooth_ + 1, (nb - 1) * sizeof(float));   // skip DC
        std::nth_element(sorted, sorted + (nb - 1) / 2, sorted + (nb - 1));
        const float snr = vibPeakDb_ - dsp::powerToDb(sorted[(nb - 1) / 2]);
        show = vibPeakShown_
                   ? vibPeakDb_ >= VIB_PEAK_HIDE_DB && snr >= VIB_PEAK_SNR_OFF_DB
                   : vibPeakDb_ >= VIB_PEAK_SHOW_DB && snr >= VIB_PEAK_SNR_ON_DB;
        if (show) {
            vibPeakBar_ = (int)(vibPeakHz_ / fmax * kBars);
            if (vibPeakBar_ >= kBars) vibPeakBar_ = kBars - 1;
        }
    }
    vibPeakShown_ = show;

    // Velocity RMS over 10 Hz..min(1 kHz, Nyquist): integrate a(f) / (2 pi f).
    double sum = 0;
    const float hi = VIB_VEL_HI_HZ < fmax ? VIB_VEL_HI_HZ : fmax;
    for (size_t k = 1; k < nb; ++k) {
        float f = k * binHz;
        if (f < VIB_VEL_LO_HZ || f >= hi) continue;
        double amp = sqrt(vibSmooth_[k] / dsp::kHannEnbw) * 9806.65;   // peak, mm/s^2
        double v = amp / (2.0 * M_PI * f);
        sum += v * v / 2.0;
    }
    vibVel_ = (float)sqrt(sum);
    haveVib_ = true;
}

void StatusScreen::drawVibrationStatic() {
    const float fmax = kVibRate / 2.0f;
    char lbl[8];
    for (int f = 0; f <= (int)fmax; f += 200) {
        snprintf(lbl, sizeof lbl, "%d", f);
        int lw = Display::textWidth(strlen(lbl), 1);
        int lx = (int)(f / fmax * W) - lw / 2;
        if (lx < 0) lx = 0;
        if (lx + lw > W) lx = W - lw;
        d_.drawText(lx, SPEC_Y + SPEC_H + 2, lbl, GREY, BG, 1);
    }
}

void StatusScreen::drawVibration() {
    char buf[16];
    if (haveVib_ && vibPeakBar_ >= 0) {
        snprintf(buf, sizeof buf, "%5.0f Hz", vibPeakHz_);
        d_.drawText(4, 24, buf, YELLOW, BG, 2);
    } else {
        d_.drawText(4, 24, "  --- Hz", GREY, BG, 2);
    }
    if (haveVib_) snprintf(buf, sizeof buf, "%5.2fmm/s", vibVel_);
    else snprintf(buf, sizeof buf, "%9s", "");
    d_.drawText(W - 4 - Display::textWidth(9, 2), 24, buf, WHITE, BG, 2);

    for (int b = 0; b < kBars; ++b) {
        const int x = b * BAR_PITCH;
        const int h = haveVib_ ? vibDbToBarH(barDb_[b]) : 0;
        const int top = SPEC_Y + SPEC_H - h;
        d_.fillRect(x, SPEC_Y, BAR_W, SPEC_H - h, BG);
        d_.fillRect(x, top, BAR_W, h, b == vibPeakBar_ ? YELLOW : BAR);
        if (haveVib_) {
            int ch = vibDbToBarH(capDb_[b]);
            if (ch > h && ch > 0) d_.fillRect(x, SPEC_Y + SPEC_H - ch, BAR_W, 1, WHITE);
        }
    }
}
