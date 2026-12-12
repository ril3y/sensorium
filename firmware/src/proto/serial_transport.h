#pragma once
// Transport over the board's serial console: a UART behind a USB-serial chip
// (HardwareSerial). Boards with the S3's native USB use UsbJtagTransport instead.

#include <Arduino.h>
#include "transport.h"

template <class Port>
class SerialTransportT : public Transport {
public:
    SerialTransportT(Port& port, uint32_t baud) : port_(port), baud_(baud) {}
    const char* name() const override { return "serial"; }
    bool begin() override {
        port_.setRxBufferSize(4096);
        port_.setTxBufferSize(4096);
        port_.begin(baud_);
        return true;
    }
    bool connected() const override { return true; }
    int available() override { return port_.available(); }
    int read(uint8_t* buf, size_t len) override { return port_.read(buf, len); }
    // Keep writing until everything is out (or nothing moves for a second).
    size_t write(const uint8_t* buf, size_t len) override {
        size_t done = 0;
        uint32_t t0 = millis();
        while (done < len) {
            size_t n = port_.write(buf + done, len - done);
            done += n;
            if (n == 0) {
                if (millis() - t0 > 1000) break;
                vTaskDelay(1);
            }
        }
        return done;
    }
    uint32_t baud() const { return baud_; }

private:
    Port& port_;
    uint32_t baud_;
};

using SerialTransport = SerialTransportT<decltype(Serial)>;
