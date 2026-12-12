#include "st7789_display.h"

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

struct St7789Display::Impl : public lgfx::LGFX_Device {
    lgfx::Panel_ST7789 panel;
    lgfx::Bus_SPI bus;

    explicit Impl(const St7789Config& c) {
        auto b = bus.config();
        b.spi_host = (spi_host_device_t)c.spiHost;
        b.spi_mode = 0;
        b.freq_write = c.freqHz;
        b.freq_read = 16000000;
        b.spi_3wire = true;
        b.use_lock = true;
        b.dma_channel = SPI_DMA_CH_AUTO;
        b.pin_sclk = c.sclk;
        b.pin_mosi = c.mosi;
        b.pin_miso = -1;
        b.pin_dc = c.dc;
        bus.config(b);
        panel.setBus(&bus);

        auto p = panel.config();
        p.pin_cs = c.cs;
        p.pin_rst = c.rst;
        p.pin_busy = -1;
        p.panel_width = c.panelWidth;
        p.panel_height = c.panelHeight;
        p.offset_x = c.offsetX;
        p.offset_y = c.offsetY;
        p.offset_rotation = 0;
        p.readable = false;
        p.invert = c.invert;
        p.rgb_order = false;
        p.dlen_16bit = false;
        p.bus_shared = false;
        panel.config(p);
        setPanel(&panel);
    }
};

St7789Display::~St7789Display() { delete impl_; }

bool St7789Display::begin() {
    if (!impl_) impl_ = new Impl(cfg_);
    if (!impl_->init()) return false;
    impl_->setRotation(cfg_.rotation);
    impl_->setFont(&fonts::Font0);
    impl_->fillScreen(0);
    return true;
}

int St7789Display::width() const { return impl_ ? impl_->width() : 0; }
int St7789Display::height() const { return impl_ ? impl_->height() : 0; }

void St7789Display::setBrightness(uint8_t pct) {
    if (cfg_.backlight) cfg_.backlight(cfg_.backlightCtx, pct > 100 ? 100 : pct);
}

void St7789Display::startWrite() { impl_->startWrite(); }
void St7789Display::endWrite() { impl_->endWrite(); }
void St7789Display::fillScreen(uint16_t color) { impl_->fillScreen(color); }
void St7789Display::fillRect(int x, int y, int w, int h, uint16_t color) {
    if (w > 0 && h > 0) impl_->fillRect(x, y, w, h, color);
}

void St7789Display::drawText(int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size) {
    impl_->setTextSize(size);
    impl_->setTextColor(fg, bg);
    impl_->setCursor(x, y);
    impl_->print(s);
}
