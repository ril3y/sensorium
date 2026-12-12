#pragma once
// What the command set can ask of an on-device UI. Implemented by the status screen;
// absent (nullptr) on boards without a display. Calls are safe from any task.

#include <stddef.h>
#include <stdint.h>

class UiOutput {
public:
    virtual ~UiOutput() = default;

    // Shows a message banner for `ms` milliseconds (0 = until replaced). Empty text clears it.
    // style: "info" (default), "ok", "warn", "error".
    virtual void showText(const char* text, uint32_t ms, const char* style) = 0;

    // Switches the main view by name. False if the name is unknown.
    virtual bool setView(const char* name) = 0;
    virtual const char* viewName() const = 0;
    virtual size_t viewCount() const = 0;
    virtual const char* viewNameAt(size_t i) const = 0;

    // Screen power. brightnessPct is the level when on (1-100); timeoutS turns the screen
    // off after that long without a button press or host message (0 = never).
    virtual void setScreenConfig(uint8_t brightnessPct, uint32_t timeoutS) = 0;
    virtual uint8_t screenBrightness() const = 0;
    virtual uint32_t screenTimeoutS() const = 0;
    // Turns the screen on or off now (off: until a button press, a message or on()).
    virtual void setScreenOn(bool on) = 0;
    virtual bool screenOn() const = 0;
    // Activity: wakes the screen and restarts the idle timer.
    virtual void wake() = 0;
    // True while the UI does heavy continuous work (e.g. a streaming view) and wants the
    // CPU at full speed.
    virtual bool needsFullSpeed() const { return false; }
};
