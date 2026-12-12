#pragma once
// M5StickS3 (ESP32-S3-PICO-1-N8R8: 8 MB flash, 8 MB PSRAM). From M5Stack's docs and the
// M5Unified / M5GFX board tables.

namespace m5sticks3 {

// Internal I2C: BMI270 0x68, ES8311 0x18, M5PM1 0x6E.
constexpr int I2C_SDA = 47;
constexpr int I2C_SCL = 48;

// ES8311 codec on I2S (mic in, speaker out).
constexpr int I2S_MCLK = 18;
constexpr int I2S_BCLK = 17;
constexpr int I2S_WS   = 15;
constexpr int I2S_DOUT = 14;   // to codec DAC (speaker)
constexpr int I2S_DIN  = 16;   // from codec ADC (mic)

// 1.14" ST7789V2 LCD, 135x240, on SPI3.
constexpr int LCD_MOSI = 39;
constexpr int LCD_SCLK = 40;
constexpr int LCD_CS   = 41;
constexpr int LCD_DC   = 45;
constexpr int LCD_RST  = 21;
constexpr int LCD_BL   = 38;   // backlight PWM

constexpr int BTN_A = 11;      // front button, active low
constexpr int BTN_B = 12;      // side button, active low
// The power button is read through the M5PM1.

// M5PM1 GPIOs.
constexpr int PM1_CHG_STAT = 0;   // charger status, low = charging
constexpr int PM1_L3B_EN   = 2;   // peripheral (LCD) power switch
constexpr int PM1_SPK_EN   = 3;   // speaker amplifier enable
constexpr int PM1_IMU_INT  = 4;   // BMI270 interrupt (wake-on-motion)

constexpr uint8_t ADDR_BMI270 = 0x68;
constexpr uint8_t ADDR_ES8311 = 0x18;
constexpr uint8_t ADDR_M5PM1  = 0x6E;

}  // namespace m5sticks3
