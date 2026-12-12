#include "frame.h"
#include <string.h>
#include "version.h"

namespace proto {

uint16_t crc16(const uint8_t* d, size_t len, uint16_t crc) {
    while (len--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; ++i) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

size_t encode(uint8_t* out, MsgType type, uint16_t seq, const uint8_t* payload, uint16_t len) {
    out[0] = kMagic0;
    out[1] = kMagic1;
    out[2] = PROTO_VERSION;
    out[3] = (uint8_t)type;
    out[4] = seq & 0xFF;  out[5] = seq >> 8;
    out[6] = len & 0xFF;  out[7] = len >> 8;
    if (len && payload != out + kHeaderLen) memmove(out + kHeaderLen, payload, len);
    uint16_t c = crc16(out + 2, 6 + len);
    out[kHeaderLen + len] = c & 0xFF;
    out[kHeaderLen + len + 1] = c >> 8;
    return kOverhead + len;
}

bool Parser::push(uint8_t b) {
    switch (state_) {
    case State::Magic0:
        if (b == kMagic0) state_ = State::Magic1;
        return false;
    case State::Magic1:
        state_ = (b == kMagic1) ? State::Header : (b == kMagic0 ? State::Magic1 : State::Magic0);
        pos_ = 0;
        return false;
    case State::Header:
        hdr_[pos_++] = b;
        if (pos_ == 6) {
            len_ = hdr_[4] | (hdr_[5] << 8);
            pos_ = 0;
            if (len_ > cap_) { state_ = State::Magic0; return false; }
            state_ = len_ ? State::Payload : State::Crc;
        }
        return false;
    case State::Payload:
        buf_[pos_++] = b;
        if (pos_ == len_) { pos_ = 0; state_ = State::Crc; }
        return false;
    case State::Crc:
        crc_[pos_++] = b;
        if (pos_ < 2) return false;
        state_ = State::Magic0;
        {
            uint16_t c = crc16(hdr_, 6);
            c = crc16(buf_, len_, c);
            if (c != (crc_[0] | (crc_[1] << 8))) { ++crcErrors_; return false; }
        }
        return true;
    }
    return false;
}

}  // namespace proto
