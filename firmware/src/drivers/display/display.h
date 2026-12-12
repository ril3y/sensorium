#pragma once
// Abstract small colour display. Just the primitives the status UI needs; boards
// without a screen return nullptr from Board::display().

#include <stddef.h>
#include <stdint.h>

// RGB565 helper.
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

class Display {
public:
    virtual ~Display() = default;
    virtual const char* name() const = 0;
    virtual bool begin() = 0;

    virtual int width() const = 0;    // in the current (landscape) orientation
    virtual int height() const = 0;
    virtual void setBrightness(uint8_t pct) = 0;   // 0 = backlight off

    // Batch drawing between these for speed (one bus transaction).
    virtual void startWrite() {}
    virtual void endWrite() {}

    virtual void fillScreen(uint16_t color) = 0;
    virtual void fillRect(int x, int y, int w, int h, uint16_t color) = 0;
    // Built-in 6x8 font scaled by `size`. Glyph cells are painted with `bg`, so
    // redrawing text in place does not flicker (pad strings to a fixed width).
    virtual void drawText(int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size = 1) = 0;
    static constexpr int textWidth(int chars, uint8_t size) { return chars * 6 * size; }

    // Screenshots. These panels can't be read back (no MISO), so a driver may keep a RAM
    // copy of everything it draws. snapshot() copies width()*height() RGB565 pixels,
    // row-major, high byte first, into dst (len bytes); false if there is no copy.
    virtual bool canSnapshot() const { return false; }
    virtual bool snapshot(uint8_t* dst, size_t len) { (void)dst; (void)len; return false; }
    static constexpr int textHeight(uint8_t size) { return 8 * size; }
};
