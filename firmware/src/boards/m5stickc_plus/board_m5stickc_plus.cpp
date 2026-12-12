// Board A: M5StickC Plus. All wiring knowledge for this board lives in this directory.

#include <Arduino.h>
#include <Wire.h>

#include "hal/board.h"
#include "pins.h"
#include "drivers/bus/i2c_bus.h"
#include "drivers/imu/mpu6886.h"
#include "drivers/power/axp192.h"
#include "drivers/mic/pdm_mic.h"
#include "drivers/display/st7789_display.h"
#include <driver/spi_common.h>

using namespace m5stickc_plus;

namespace {

class M5StickCPlusBoard : public Board {
public:
    M5StickCPlusBoard()
        : bus_(Wire),
          imu_(bus_, ADDR_MPU6886),
          pmic_(bus_, ADDR_AXP192),
          mic_("SPM1423", MIC_CLK, MIC_DATA),
          lcd_(St7789Config{
              /*spiHost*/ SPI3_HOST,
              LCD_MOSI, LCD_SCLK, LCD_CS, LCD_DC, LCD_RST,
              /*panel*/ 135, 240, /*offset*/ 52, 40,
              /*invert*/ true, /*freq*/ 40000000, /*rotation*/ 1,
              &M5StickCPlusBoard::setBacklight, this}) {}

    bool begin() override {
        pinMode(LED_RED, OUTPUT);
        pinMode(BTN_A, INPUT);   // external pull-ups; GPIO37/39 are input-only
        pinMode(BTN_B, INPUT);
        setStatusLed(false);

        if (!bus_.begin(I2C_SDA, I2C_SCL, I2C_HZ)) return false;

        powerOk_ = pmic_.begin();
        // The SPM1423 mic is fed from the AXP192 GPIO0 LDO on this board.
        if (powerOk_) {
            pmic_.setGpio0Ldo(true, 3300);
            pmic_.setLdo(3, true, 3000);   // LCD controller supply
        }
        delay(20);

        imuOk_ = imu_.begin();   // absent on the Plus SE; imu() then returns nullptr
        micOk_ = mic_.begin(kCaps.micDefaultRateHz);
        lcdOk_ = powerOk_ && lcd_.begin();   // no PMIC = no LCD power
        if (lcdOk_) lcd_.setBrightness(60);
        return true;
    }

    const BoardCaps& caps() const override { return kCaps; }
    I2cBus* i2c() override { return &bus_; }
    Imu*    imu() override { return imuOk_ ? &imu_ : nullptr; }
    Power*  power() override { return powerOk_ ? &pmic_ : nullptr; }
    Mic*    mic() override { return micOk_ ? &mic_ : nullptr; }
    Display* display() override { return lcdOk_ ? &lcd_ : nullptr; }

    bool hasStatusLed() const override { return true; }
    void setStatusLed(bool on) override { digitalWrite(LED_RED, on ? LOW : HIGH); }

    bool hasBuzzer() const override { return true; }
    void beep(uint32_t hz, uint32_t ms) override {
        constexpr int ch = 0;
        ledcSetup(ch, 2000, 10);
        ledcAttachPin(BUZZER, ch);
        ledcWriteTone(ch, hz);
        delay(ms);
        ledcWriteTone(ch, 0);
        ledcDetachPin(BUZZER);
    }

    int  buttonCount() const override { return 2; }
    bool buttonDown(int i) const override {
        if (i == 0) return digitalRead(BTN_A) == LOW;   // front "M5" button
        if (i == 1) return digitalRead(BTN_B) == LOW;   // side button
        return false;
    }
    const char* buttonName(int i) const override { return i == 0 ? "A" : i == 1 ? "B" : "?"; }

private:
    // Backlight LED runs off AXP192 LDO2: ~2.5 V is barely lit, 3.3 V is full.
    static void setBacklight(void* ctx, uint8_t pct) {
        auto* self = static_cast<M5StickCPlusBoard*>(ctx);
        if (pct == 0) self->pmic_.setLdo(2, false);
        else self->pmic_.setLdo(2, true, 2500 + pct * 8);
    }

    static constexpr BoardCaps kCaps = {
        /*id*/                 "m5stickc_plus",
        /*displayName*/        "M5StickC Plus SE (no IMU)",
        /*hasPsram*/           false,
        /*imuIntWired*/        false,
        /*imuMaxRateHz*/       4000,
        /*micDefaultRateHz*/   16000,
        /*captureBufferBytes*/ 96 * 1024,   // 3 s at 16 kHz
        /*ringSamples*/        16384,       // ~1 s at 16 kHz
    };

    I2cBus  bus_;
    Mpu6886 imu_;
    Axp192  pmic_;
    PdmMic  mic_;
    St7789Display lcd_;
    bool imuOk_ = false, powerOk_ = false, micOk_ = false, lcdOk_ = false;
};

constexpr BoardCaps M5StickCPlusBoard::kCaps;

}  // namespace

Board& board() {
    static M5StickCPlusBoard instance;
    return instance;
}
