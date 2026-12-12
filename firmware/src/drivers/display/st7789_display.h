#pragma once
// ST7789 SPI LCD (via LovyanGFX). Pins, panel geometry and backlight control come
// from the board, so this driver carries no board knowledge.

#include "display.h"

struct St7789Config {
    int      spiHost;          // spi_host_device_t (e.g. SPI3_HOST / VSPI_HOST)
    int8_t   mosi, sclk, cs, dc, rst;
    uint16_t panelWidth, panelHeight;   // native (portrait) size
    uint16_t offsetX, offsetY;          // controller RAM offset of the visible area
    bool     invert;
    uint32_t freqHz;
    uint8_t  rotation;                  // 0-3; 1 or 3 = landscape
    // Backlight is often not a GPIO (e.g. a PMIC rail): the board supplies it.
    void   (*backlight)(void* ctx, uint8_t pct);
    void*    backlightCtx;
};

class St7789Display : public Display {
public:
    explicit St7789Display(const St7789Config& cfg) : cfg_(cfg) {}
    ~St7789Display() override;

    const char* name() const override { return "ST7789"; }
    bool begin() override;
    int width() const override;
    int height() const override;
    void setBrightness(uint8_t pct) override;
    void startWrite() override;
    void endWrite() override;
    void fillScreen(uint16_t color) override;
    void fillRect(int x, int y, int w, int h, uint16_t color) override;
    void drawText(int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size = 1) override;
    bool canSnapshot() const override;
    bool snapshot(uint8_t* dst, size_t len) override;

private:
    struct Impl;               // keeps LovyanGFX out of this header
    St7789Config cfg_;
    Impl* impl_ = nullptr;
};
