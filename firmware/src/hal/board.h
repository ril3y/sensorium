#pragma once
// Board abstraction. Each board lives in src/boards/<name>/ and implements Board plus
// the free function board(). platformio.ini compiles exactly one board directory per env.
//
// Code above this layer (app, protocol, DSP) only sees these interfaces; it never
// includes a board header or a concrete driver.

#include <stddef.h>
#include <stdint.h>

class I2cBus;
class Imu;
class Power;
class Mic;
class Display;

struct BoardCaps {
    const char* id;               // stable board id reported to the host, e.g. "m5stickc_plus"
    const char* displayName;
    bool     hasPsram;
    bool     imuIntWired;         // IMU interrupt reaches a GPIO (wake-on-motion without polling)
    uint32_t imuMaxRateHz;
    uint32_t micDefaultRateHz;
    size_t   captureBufferBytes;  // budget for the raw capture buffer
    size_t   ringSamples;         // live history (power of 2); bounds pretrigger_ms
};

// Wake sources for Board::powerOff (bitmask).
enum WakeSource : uint32_t {
    kWakeButton = 1u << 0,   // a button press (always included where supported)
    kWakeTimer  = 1u << 1,   // after a number of seconds
    kWakeMotion = 1u << 2,   // IMU motion interrupt
    kWakeUsb    = 1u << 3,   // USB power plugged in
};

class Board {
public:
    virtual ~Board() = default;

    // Brings up buses, power rails and every sensor. Returns false only if the board
    // cannot run at all; individual sensors that fail come back as nullptr below.
    virtual bool begin() = 0;
    virtual const BoardCaps& caps() const = 0;

    virtual I2cBus* i2c() = 0;     // primary sensor bus, may be nullptr
    virtual Imu*    imu() = 0;     // nullptr if absent or failed to init
    virtual Power*  power() = 0;
    virtual Mic*    mic() = 0;
    virtual Display* display() { return nullptr; }   // optional status screen

    // Generic outputs (optional; default no-op). Report what exists via hasX().
    virtual bool hasStatusLed() const { return false; }
    virtual void setStatusLed(bool /*on*/) {}
    virtual bool hasBuzzer() const { return false; }
    virtual const char* beepKind() const { return "buzzer"; }   // "buzzer" or "speaker"
    virtual void beep(uint32_t /*hz*/, uint32_t /*ms*/) {}

    // Momentary buttons, polled. Index 0 is the main (front) button.
    virtual int  buttonCount() const { return 0; }
    virtual bool buttonDown(int /*i*/) const { return false; }
    virtual const char* buttonName(int /*i*/) const { return "?"; }
    // A power button read through a power chip (I2C, so poll it slowly). down = held now;
    // pressedSince = it went down at some point since the last call (catches short taps
    // between polls). False if it can't be read.
    virtual bool hasPowerButton() const { return false; }
    virtual bool readPowerButton(bool& /*down*/, bool& /*pressedSince*/) { return false; }

    // Power management. powerOffWakeSources() == 0 means the board can't power itself off.
    // powerOff() returns only on failure; the device is off (or restarting) otherwise.
    virtual uint32_t powerOffWakeSources() const { return 0; }
    // motionG / motionMs: wake when the IMU sees more than motionG of movement lasting
    // motionMs (lower g or shorter ms = more sensitive).
    virtual bool powerOff(uint32_t /*wake*/, uint32_t /*timerS*/, float /*motionG*/, uint32_t /*motionMs*/) {
        return false;
    }
    virtual const char* wakeReason() const { return "reset"; }
    // Reboots into the ROM bootloader for flashing over USB, if the board can do that.
    virtual bool enterDownloadMode() { return false; }
};

// Defined by the selected board.
Board& board();
