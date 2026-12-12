#include "usb_jtag_transport.h"

#if M5_HAS_USB_JTAG
#include <string.h>
#include <Arduino.h>
#include <hal/usb_serial_jtag_ll.h>

int UsbJtagTransport::available() {
    if (stagePos_ >= stageLen_ && usb_serial_jtag_ll_rxfifo_data_available()) {
        stalled_ = false;   // the host is talking to us again
        stageLen_ = usb_serial_jtag_ll_read_rxfifo(stage_, sizeof stage_);
        stagePos_ = 0;
    }
    return stageLen_ - stagePos_;
}

int UsbJtagTransport::read(uint8_t* buf, size_t len) {
    size_t n = 0;
    while (n < len && available() > 0) {
        size_t take = stageLen_ - stagePos_;
        if (take > len - n) take = len - n;
        memcpy(buf + n, stage_ + stagePos_, take);
        stagePos_ += take;
        n += take;
    }
    return n;
}

size_t UsbJtagTransport::write(const uint8_t* buf, size_t len) {
    size_t done = 0;
    uint32_t lastMove = millis();
    while (done < len) {
        if (usb_serial_jtag_ll_txfifo_writable()) {
            uint32_t n = usb_serial_jtag_ll_write_txfifo(buf + done, len - done);
            usb_serial_jtag_ll_txfifo_flush();   // hand the packet to the host
            done += n;
            lastMove = millis();
            stalled_ = false;
            continue;
        }
        // FIFO full: the host hasn't collected the last packet yet.
        if (stalled_) break;                     // host known absent: don't wait again
        if (millis() - lastMove >= kStallMs) {
            stalled_ = true;
            stalls_++;
            break;
        }
        // A full-speed host polls every frame (1 ms); spin briefly, then yield.
        if (millis() - lastMove < 2) delayMicroseconds(20);
        else vTaskDelay(1);
    }
    return done;
}
#endif
