// M5StickS3. All wiring knowledge for this board lives in this directory.
//
// Power: the M5PM1 switches the LCD rail (its GPIO2), the speaker amp (GPIO3), reports
// charging (GPIO0) and takes the BMI270 interrupt (GPIO4), so it can power the ESP32 off
// and back on by power button, timer or motion.

#include <Arduino.h>
#include <Wire.h>
#include <driver/spi_common.h>

#include "hal/board.h"
#include "pins.h"
#include "drivers/bus/i2c_bus.h"
#include "drivers/imu/bmi270.h"
#include "drivers/power/m5pm1.h"
#include "drivers/audio/es8311_audio.h"
#include "drivers/display/st7789_display.h"

using namespace m5sticks3;

namespace {

// BMI270 mounting on the StickS3 (M5Unified): board X = chip +Y, Y = chip -X, Z = chip +Z.
constexpr ImuAxisMap kImuMap = {{1, 0, 2}, {1, -1, 1}};
constexpr int kBacklightCh = 7;

class M5StickS3Board : public Board {
public:
    M5StickS3Board()
        : bus_(Wire),
          imu_(bus_, ADDR_BMI270, kImuMap),
          pmic_(bus_, PM1_CHG_STAT, ADDR_M5PM1),
          audio_(bus_, Es8311Pins{I2S_MCLK, I2S_BCLK, I2S_WS, I2S_DOUT, I2S_DIN}, I2S_NUM_0,
                 &M5StickS3Board::setAmp, this, ADDR_ES8311),
          lcd_(St7789Config{
              /*spiHost*/ SPI3_HOST,
              LCD_MOSI, LCD_SCLK, LCD_CS, LCD_DC, LCD_RST,
              /*panel*/ 135, 240, /*offset*/ 52, 40,
              /*invert*/ true, /*freq*/ 40000000, /*rotation*/ 1,
              &M5StickS3Board::setBacklight, this}) {}

    bool begin() override {
        pinMode(BTN_A, INPUT_PULLUP);
        pinMode(BTN_B, INPUT_PULLUP);

        // The PM1 starts at 100 kHz; begin() switches it to 400 kHz for the IMU's sake.
        if (!bus_.begin(I2C_SDA, I2C_SCL, 100000)) return false;
        powerOk_ = pmic_.begin();
        if (powerOk_) {
            bus_.setClock(400000);
            pmic_.setSingleClickReset(false);         // power button = input; double click = off
            pmic_.gpioOutput(PM1_SPK_EN, false);      // amp off until a tone plays
            pmic_.gpioOutput(PM1_L3B_EN, true);       // LCD rail on
            pmic_.gpioInput(PM1_IMU_INT);
        }
        delay(20);

        imuOk_ = imu_.begin();
        micOk_ = audio_.begin(kCaps.micDefaultRateHz);
        ledcSetup(kBacklightCh, 256, 8);              // M5GFX uses 256 Hz for this panel
        ledcAttachPin(LCD_BL, kBacklightCh);
        lcdOk_ = lcd_.begin();
        if (lcdOk_) lcd_.setBrightness(60);
        return true;
    }

    const BoardCaps& caps() const override { return kCaps; }
    I2cBus* i2c() override { return &bus_; }
    Imu*    imu() override { return imuOk_ ? &imu_ : nullptr; }
    Power*  power() override { return powerOk_ ? &pmic_ : nullptr; }
    Mic*    mic() override { return micOk_ ? &audio_ : nullptr; }
    Display* display() override { return lcdOk_ ? &lcd_ : nullptr; }

    bool hasBuzzer() const override { return micOk_; }
    const char* beepKind() const override { return "speaker"; }
    // Tone amplitude (fraction of full scale). 0.5 browned the chip out on long tones (the
    // speaker amplifier's current dips the 3.3 V rail): 2 of 12 1.5 s beeps rebooted it.
    static constexpr float kBeepAmp = 0.25f;
    void beep(uint32_t hz, uint32_t ms) override { audio_.tone(hz, ms, kBeepAmp); }

    int  buttonCount() const override { return 2; }
    bool buttonDown(int i) const override {
        if (i == 0) return digitalRead(BTN_A) == LOW;
        if (i == 1) return digitalRead(BTN_B) == LOW;
        return false;
    }
    const char* buttonName(int i) const override { return i == 0 ? "A" : i == 1 ? "B" : "?"; }
    bool hasPowerButton() const override { return powerOk_; }
    bool readPowerButton(bool& down, bool& pressedSince) override {
        return powerOk_ && pmic_.readButton(down, pressedSince);
    }

    uint32_t powerOffWakeSources() const override {
        if (!powerOk_) return 0;
        return kWakeButton | kWakeTimer | kWakeUsb | (imuOk_ ? kWakeMotion : 0);
    }

    bool powerOff(uint32_t wake, uint32_t timerS, float motionG, uint32_t motionMs) override {
        if (!powerOk_) return false;
        bool motion = (wake & kWakeMotion) && imuOk_;
        if (motion && !imu_.armMotionWake(motionG, motionMs)) return false;
        if (lcdOk_) { lcd_.setBrightness(0); }
        // USB plug-in wakes the PM1 on its own (VIN wake); nothing to arm.
        return pmic_.powerOff((wake & kWakeTimer) ? timerS : 0, motion ? PM1_IMU_INT : -1,
                              /*keepLdo*/ motion);
    }

    const char* wakeReason() const override {
        if (!powerOk_) return "reset";
        uint8_t w = pmic_.wakeSource();
        if (w & M5pm1::kWakeGpio) return "motion";   // GPIO4 is the only wake GPIO we arm
        return M5pm1::wakeName(w);
    }

    bool enterDownloadMode() override { return powerOk_ && pmic_.enterDownloadMode(); }

private:
    static void setBacklight(void*, uint8_t pct) {
        // 0 = off; otherwise 16..255 (M5GFX's minimum duty for this panel).
        ledcWrite(kBacklightCh, pct == 0 ? 0 : 16 + (uint32_t)pct * 239 / 100);
    }
    static void setAmp(void* ctx, bool on) {
        static_cast<M5StickS3Board*>(ctx)->pmic_.gpioOutput(PM1_SPK_EN, on);
    }

    static constexpr BoardCaps kCaps = {
        /*id*/                 "m5sticks3",
        /*displayName*/        "M5StickS3",
        /*hasPsram*/           true,
        /*imuIntWired*/        true,          // via the M5PM1 (wake-on-motion)
        /*imuMaxRateHz*/       1600,
        /*micDefaultRateHz*/   16000,
        /*captureBufferBytes*/ 4u << 20,      // 4 MB of PSRAM: ~131 s at 16 kHz, ~44 s at 48 kHz
        /*ringSamples*/        1u << 18,      // 512 KB: pretrigger up to ~8 s at 16 kHz
    };

    I2cBus  bus_;
    Bmi270  imu_;
    M5pm1   pmic_;
    Es8311Audio audio_;
    St7789Display lcd_;
    bool imuOk_ = false, powerOk_ = false, micOk_ = false, lcdOk_ = false;
};

constexpr BoardCaps M5StickS3Board::kCaps;

}  // namespace

Board& board() {
    static M5StickS3Board instance;
    return instance;
}
