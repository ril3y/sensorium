#include "st7789_display.h"

#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>

struct St7789Display::Impl : public lgfx::LGFX_Device {
    lgfx::Panel_ST7789 panel;
    lgfx::Bus_SPI bus;
    // Screenshot copy: every primitive is drawn here too, with the same library and font,
    // so it matches the panel pixel for pixel. PSRAM only; boards without it have none.
    lgfx::LGFX_Sprite shadow;
    uint8_t* shadowBuf = nullptr;
    size_t shadowBytes = 0;
    SemaphoreHandle_t mtx = nullptr;   // UI task draws, protocol task copies
    struct Lock {
        SemaphoreHandle_t m;
        explicit Lock(SemaphoreHandle_t m) : m(m) { xSemaphoreTake(m, portMAX_DELAY); }
        ~Lock() { xSemaphoreGive(m); }
    };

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
    if (!impl_->shadowBuf) {
        const size_t bytes = (size_t)impl_->width() * impl_->height() * 2;
        impl_->shadowBuf = (uint8_t*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        impl_->mtx = impl_->shadowBuf ? xSemaphoreCreateMutex() : nullptr;
        if (impl_->shadowBuf && impl_->mtx) {
            impl_->shadowBytes = bytes;
            impl_->shadow.setBuffer(impl_->shadowBuf, impl_->width(), impl_->height(), 16);
            impl_->shadow.setFont(&fonts::Font0);
            impl_->shadow.fillScreen(0);
        } else if (impl_->shadowBuf) {
            heap_caps_free(impl_->shadowBuf);
            impl_->shadowBuf = nullptr;
        }
    }
    return true;
}

bool St7789Display::canSnapshot() const { return impl_ && impl_->shadowBytes; }

bool St7789Display::snapshot(uint8_t* dst, size_t len) {
    if (!canSnapshot() || len < impl_->shadowBytes) return false;
    Impl::Lock lk(impl_->mtx);
    memcpy(dst, impl_->shadowBuf, impl_->shadowBytes);
    return true;
}

int St7789Display::width() const { return impl_ ? impl_->width() : 0; }
int St7789Display::height() const { return impl_ ? impl_->height() : 0; }

void St7789Display::setBrightness(uint8_t pct) {
    if (cfg_.backlight) cfg_.backlight(cfg_.backlightCtx, pct > 100 ? 100 : pct);
}

void St7789Display::startWrite() { impl_->startWrite(); }
void St7789Display::endWrite() { impl_->endWrite(); }
void St7789Display::fillScreen(uint16_t color) {
    impl_->fillScreen(color);
    if (impl_->shadowBytes) {
        Impl::Lock lk(impl_->mtx);
        impl_->shadow.fillScreen(color);
    }
}

void St7789Display::fillRect(int x, int y, int w, int h, uint16_t color) {
    if (w <= 0 || h <= 0) return;
    impl_->fillRect(x, y, w, h, color);
    if (impl_->shadowBytes) {
        Impl::Lock lk(impl_->mtx);
        impl_->shadow.fillRect(x, y, w, h, color);
    }
}

template <typename G>
static void text(G& g, int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size) {
    g.setTextSize(size);
    g.setTextColor(fg, bg);
    g.setCursor(x, y);
    g.print(s);
}

void St7789Display::drawText(int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size) {
    text(*impl_, x, y, s, fg, bg, size);
    if (impl_->shadowBytes) {
        Impl::Lock lk(impl_->mtx);
        text(impl_->shadow, x, y, s, fg, bg, size);
    }
}
