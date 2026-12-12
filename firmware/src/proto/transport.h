#pragma once
// A byte-stream link to the host. Serial today; BLE and Wi-Fi implement the same
// interface later, and a Session runs the protocol over any of them unchanged.

#include <stddef.h>
#include <stdint.h>

class Transport {
public:
    virtual ~Transport() = default;
    virtual const char* name() const = 0;
    virtual bool begin() = 0;
    virtual bool connected() const = 0;
    // True if connected() reflects a real peer (BLE); false for links that cannot tell (UART).
    virtual bool reportsConnection() const { return false; }
    virtual int available() = 0;
    virtual int read(uint8_t* buf, size_t len) = 0;
    virtual size_t write(const uint8_t* buf, size_t len) = 0;
    // write() for the peer of link generation gen only: returns 0 without sending once the
    // link has moved on. Transports with a single fixed peer just write.
    virtual size_t writeFor(uint32_t gen, const uint8_t* buf, size_t len) {
        (void)gen;
        return write(buf, len);
    }
    // Largest write the link handles in one go (BLE: MTU - 3). Session chunks to this.
    virtual size_t maxWrite() const { return 4096; }
    // Received bytes thrown away because the receive buffer was full (0 if it can't happen).
    virtual uint32_t rxDropped() const { return 0; }
    // Changes whenever the peer changes (connect / disconnect). A reply started for one peer
    // is abandoned if this moves, so it never reaches the next one. 0 = single fixed peer.
    virtual uint32_t linkGeneration() const { return 0; }
};
