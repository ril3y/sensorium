#pragma once

#include <atomic>
// Live status screen, run as its own low-priority task. It only reads state other
// modules publish, so it never blocks acquisition or the protocol.
//
//   header   : title, firmware version, one activity pill per link (USB, BLE)
//   view     : "level"     mic level meter with peak hold
//              "spectrum"  live log-frequency mic spectrum and dominant frequency
//              "motion"    tilt ball, live x/y/z accel bars, |a|, tilt angle, gyro
//              "vibration" live accel spectrum (x+y+z) from the IMU FIFO at 1600 Hz,
//                          dominant frequency and velocity RMS (ISO 10816, mm/s)
//   Only views the board can show are offered (no mic: no level/spectrum, etc.).
//   band     : state (LISTENING / CAPTURE ...) or a host message banner
//   footer   : battery, uptime, heartbeat
//
// Front button (board button 0) cycles views; the host can also set the view.
// The vibration view streams the IMU FIFO under an ImuLease and hands it back the moment a
// host capture asks for it.

#include <freertos/FreeRTOS.h>
#include <stdint.h>
#include "app/ui_output.h"
#include "drivers/power/power.h"

class Display;
class Board;
class Imu;
class ImuLease;
class AudioAcquisition;
class CaptureEngine;
class Session;
class Transport;

struct StatusLink {
    const char*      label;       // shown in a header pill, e.g. "USB", "BLE"
    const Session*   session;
    const Transport* transport;
};

struct StatusSources {
    static constexpr int kMaxLinks = 2;
    StatusLink        links[kMaxLinks];
    int               linkCount;
    AudioAcquisition* audio;      // nullptr if the board has no mic
    CaptureEngine*    captures;
    Power*            power;      // nullptr if unavailable
    const Board*      board;      // for buttons; may be nullptr
    Imu*              imu;        // nullptr if the board has no IMU
    ImuLease*         imuLease;   // required for the vibration view
};

class StatusScreen : public UiOutput {
public:
    enum View : uint8_t { kLevel = 0, kSpectrum, kMotion, kVibration, kViewCount };

    StatusScreen(Display& d, const StatusSources& src);
    void start(int core, uint32_t framePeriodMs = 50);

    // UiOutput
    void showText(const char* text, uint32_t ms, const char* style) override;
    bool setView(const char* name) override;
    const char* viewName() const override;
    size_t viewCount() const override { return availCount_; }
    const char* viewNameAt(size_t i) const override;   // i-th available view
    void setScreenConfig(uint8_t brightnessPct, uint32_t timeoutS) override;
    uint8_t screenBrightness() const override { return brightness_; }
    uint32_t screenTimeoutS() const override { return timeoutS_; }
    void setScreenOn(bool on) override;
    bool screenOn() const override { return !asleep_; }
    void wake() override;
    bool needsFullSpeed() const override { return vibState_ == kVibRunning; }
    // A debounced button press (from ButtonEvents' task; idx -1 = power key). On a dark
    // screen it only wakes it; otherwise it counts as activity, and button 0 cycles views.
    void buttonPressed(int8_t idx);

private:
    static constexpr size_t kFftN = 512;   // display spectrum: ~31 Hz bins at 16 kHz
    static constexpr int kBars = 48;
    static constexpr size_t kMsgMax = 80;

    static void taskEntry(void* self);
    void run();
    bool updateScreenPower(uint32_t now);   // false while the screen is off
    void takeMessage(uint32_t now);

    void drawChrome();
    void drawViewStatic();
    void updateLevel(uint32_t now);
    void updateSpectrum();
    void drawHeader(uint32_t now);
    void drawLevel();
    void drawSpectrum();
    void drawBand(uint32_t now);
    bool viewAvailable(uint8_t v) const;

    // motion view
    void updateMotion();
    void drawMotionStatic();
    void drawMotion();
    // vibration view
    void vibStart();
    void vibStop();
    void updateVibration();
    void drawVibrationStatic();
    void drawVibration();
    void drawFooter(uint32_t now);

    Display& d_;
    StatusSources src_;
    uint32_t periodMs_ = 50;

    // view (written by any task, applied by the UI task)
    volatile uint8_t view_ = kLevel;
    uint8_t avail_[kViewCount] = {};
    uint8_t availCount_ = 0;
    uint8_t shownView_ = 0xFF;

    // screen power (settings written by any task, applied by the UI task)
    volatile uint8_t brightness_ = 60;
    volatile uint32_t timeoutS_ = 0;
    // wantOn_, asleep_, lastActivityMs_ and frontPresses_ change only under scrMux_, so a
    // wake, an "off" and the idle timeout are applied in the order they happen.
    portMUX_TYPE scrMux_ = portMUX_INITIALIZER_UNLOCKED;
    volatile bool wantOn_ = true;      // false: off by request or idle timeout, until activity
    volatile bool asleep_ = false;     // the backlight is off
    volatile uint32_t lastActivityMs_ = 0;
    volatile uint32_t frontPresses_ = 0;
    uint32_t seenFront_ = 0;
    uint8_t appliedBright_ = 0xFF;

    // level meter
    int16_t win_[kFftN];
    float levelDb_ = -120, holdDb_ = -120;
    uint32_t holdUntilMs_ = 0;
    bool haveAudio_ = false;

    // spectrum
    alignas(16) float re_[kFftN];   // aligned for the SIMD FFT
    alignas(16) float im_[kFftN];
    float hann_[kFftN];
    float smooth_[kFftN / 2 + 1];
    float barDb_[kBars], capDb_[kBars];
    bool haveSpectrum_ = false;
    uint32_t specRate_ = 0;
    float peakHz_ = 0, peakDb_ = -120;
    int peakBar_ = -1;

    // message banner: written by showText() under msgMux_, picked up by the UI task
    portMUX_TYPE msgMux_ = portMUX_INITIALIZER_UNLOCKED;
    char pendingText_[kMsgMax + 1] = {};
    uint32_t pendingMs_ = 0;
    uint8_t pendingStyle_ = 0;
    volatile uint32_t pendingSeq_ = 0;
    uint32_t takenSeq_ = 0;
    char msgText_[kMsgMax + 1] = {};
    uint8_t msgStyle_ = 0;
    uint32_t msgUntilMs_ = 0;
    bool msgForever_ = false;
    int bandMode_ = -1;            // what the band showed last frame (to clear on change)

    // link activity
    uint32_t lastReqCount_[StatusSources::kMaxLinks] = {};
    uint32_t flashUntilMs_[StatusSources::kMaxLinks] = {};

    // motion
    float mAx_ = 0, mAy_ = 0, mAz_ = 0, mGyro_ = 0;
    bool haveMotion_ = false;
    int dotX_ = -1, dotY_ = -1;            // last drawn ball position (-1 = none)

    // vibration: the last kFftN accel frames per axis, from the FIFO
    static constexpr uint32_t kVibRate = 1600;
    enum VibState : uint8_t { kVibOff, kVibRunning, kVibHost, kVibError };
    // Written by the UI task (core 1), read by the protocol task's clock governor (core 0).
    std::atomic<uint8_t> vibState_{kVibOff};
    int16_t vibRing_[3][kFftN];
    size_t vibPos_ = 0, vibFill_ = 0;
    float vibLsbPerG_ = 4096;
    float vibSmooth_[kFftN / 2 + 1];
    bool haveVib_ = false;
    float vibPeakHz_ = 0, vibPeakDb_ = -120, vibVel_ = 0, vibRmsG_ = 0;
    int vibPeakBar_ = -1;
    bool vibPeakShown_ = false;
    uint32_t vibOverflows_ = 0;

    PowerStatus pwr_;
    bool pwrOk_ = false;
    uint32_t nextPwrMs_ = 0;
};
