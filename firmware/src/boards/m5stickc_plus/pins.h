#pragma once
// M5StickC Plus / Plus SE pin map (NOT Plus2). The SE variant has no MPU6886 fitted;
// the board code probes for it and reports imu() == nullptr when absent.
// TODO (bring-up checklist, docs/m5-sensor-mcp.md 3.1): verify against the schematic.

namespace m5stickc_plus {

constexpr int I2C_SDA = 21;     // internal bus: MPU6886 0x68, BM8563 0x51, AXP192 0x34
constexpr int I2C_SCL = 22;
constexpr uint32_t I2C_HZ = 400000;

constexpr int MIC_CLK  = 0;     // SPM1423 PDM clock
constexpr int MIC_DATA = 34;    // SPM1423 PDM data

constexpr int LED_RED  = 10;    // active low
constexpr int IR_LED   = 9;
constexpr int BUZZER   = 2;
constexpr int BTN_A    = 37;
constexpr int BTN_B    = 39;

// 1.14" ST7789V2 LCD, 135x240. Backlight = AXP192 LDO2, panel logic = AXP192 LDO3.
constexpr int LCD_MOSI = 15;
constexpr int LCD_SCLK = 13;
constexpr int LCD_CS   = 5;
constexpr int LCD_DC   = 23;
constexpr int LCD_RST  = 18;

constexpr int IMU_INT  = -1;    // unknown; not believed to be routed on this revision

constexpr uint8_t ADDR_AXP192  = 0x34;
constexpr uint8_t ADDR_BM8563  = 0x51;
constexpr uint8_t ADDR_MPU6886 = 0x68;

}  // namespace m5stickc_plus
