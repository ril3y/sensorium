#pragma once
// M5PM1 power-management MCU (I2C 0x6E), used on the M5StickS3 and other ESP32-S3 M5
// devices. Battery/VIN voltages, charge enable, its 5 GPIOs (board-specific wiring),
// the power button, power-off, and wake from off by timer, GPIO edge or button.
//
// Register map from M5Stack's M5PM1 library and M5Unified (both MIT licensed).

#include "power.h"
#include "drivers/bus/i2c_bus.h"

class M5pm1 : public Power {
public:
    static constexpr uint8_t kDefaultAddr = 0x6E;

    // Wake-source bits as reported by the chip (WAKE_SRC register).
    enum : uint8_t {
        kWakeTimer = 0x01, kWakeVin = 0x02, kWakePowerButton = 0x04, kWakeResetButton = 0x08,
        kWakeCommand = 0x10, kWakeGpio = 0x20, kWake5vInOut = 0x40,
    };

    // chargeStatPin: PM1 GPIO wired to the charger's CHG_STAT (low = charging), -1 if none.
    M5pm1(I2cBus& bus, int chargeStatPin = -1, uint8_t addr = kDefaultAddr)
        : bus_(bus), addr_(addr), chgPin_(chargeStatPin) {}

    const char* name() const override { return "M5PM1"; }
    bool begin() override;
    bool read(PowerStatus& s) override;

    // Wake reason of this boot (WAKE_SRC bits, read once in begin()).
    uint8_t wakeSource() const { return wake_; }
    uint8_t powerSourceBits() const { return srcBits_; }   // PWR_SRC at the last read(): bit0 VIN, bit1 5V port, bit2 battery
    static const char* wakeName(uint8_t bits);

    bool gpioOutput(uint8_t pin, bool high);      // configures the pin as push-pull output
    bool gpioInput(uint8_t pin);                  // configures the pin as input
    bool gpioRead(uint8_t pin, bool& high);
    bool setCharging(bool enable);

    // Power button: single click resets the ESP32 by default; disable that to use it as
    // an input. Double click powers off (left enabled).
    bool setSingleClickReset(bool enable);
    // Clicks since the last call: bit0 single, bit1 double. (Latched only when the PM1 has
    // an IRQ pin configured; prefer readButton.)
    uint8_t takeButtonClicks();
    // BTN_STATUS: down = held now; pressedSince = pressed since the last read (self-clearing).
    bool readButton(bool& down, bool& pressedSince);

    // Power off now. Wakes on the power button always; optionally after timerS seconds
    // (0 = no timer) and on a falling edge of wakeGpio (-1 = none), e.g. an IMU interrupt.
    // keepLdo keeps the PM1 3.3 V LDO up while off (needed if wakeGpio's source runs on it).
    bool powerOff(uint32_t timerS, int wakeGpio, bool keepLdo);
    bool enterDownloadMode();

private:
    bool rd(uint8_t reg, uint8_t& v);
    bool rd16(uint8_t reg, uint16_t& v);
    bool wr(uint8_t reg, uint8_t v);
    bool upd(uint8_t reg, uint8_t mask, uint8_t value);
    bool setFunction(uint8_t pin, uint8_t fn);   // 0 gpio, 1 irq, 2 wake, 3 special

    I2cBus& bus_;
    uint8_t addr_;
    int chgPin_;
    uint8_t wake_ = 0;
    volatile uint8_t srcBits_ = 0;
    bool ok_ = false;
};
