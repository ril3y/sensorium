#pragma once
// Wire framing shared by every transport (serial, BLE, Wi-Fi).
//
//   [0xA5][0x5A][ver u8][type u8][seq u16 LE][len u16 LE][payload ...][crc16 LE]
//
// crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over ver..payload.
// Control messages carry JSON payloads; bulk sample data rides in DATA frames.

#include <stddef.h>
#include <stdint.h>

namespace proto {

constexpr uint8_t kMagic0 = 0xA5;
constexpr uint8_t kMagic1 = 0x5A;
constexpr size_t  kHeaderLen = 8;      // magic(2) ver type seq(2) len(2)
constexpr size_t  kOverhead = kHeaderLen + 2;
constexpr size_t  kMaxPayload = 8192;   // ~4k samples per DATA frame; keeps tx buffers small

enum class MsgType : uint8_t {
    Request  = 1,   // host -> device, JSON
    Response = 2,   // device -> host, JSON, seq echoes the request
    Event    = 3,   // device -> host, JSON, unsolicited
    Data     = 4,   // device -> host, binary samples, seq echoes the request
};

uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

// Writes a whole frame into out (size >= len + kOverhead). Returns the frame length.
size_t encode(uint8_t* out, MsgType type, uint16_t seq, const uint8_t* payload, uint16_t len);

// Incremental decoder. Feed bytes; when push() returns true a full, CRC-valid frame
// is available through type()/seq()/payload()/length().
class Parser {
public:
    Parser(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}
    bool push(uint8_t b);
    void reset() { state_ = State::Magic0; pos_ = 0; }
    bool idle() const { return state_ == State::Magic0; }

    MsgType type() const { return (MsgType)hdr_[1]; }
    uint8_t version() const { return hdr_[0]; }
    uint16_t seq() const { return hdr_[2] | (hdr_[3] << 8); }
    const uint8_t* payload() const { return buf_; }
    uint16_t length() const { return len_; }
    uint32_t crcErrors() const { return crcErrors_; }

private:
    enum class State { Magic0, Magic1, Header, Payload, Crc };
    State state_ = State::Magic0;
    uint8_t hdr_[6];
    uint8_t crc_[2];
    size_t pos_ = 0;
    uint16_t len_ = 0;
    uint8_t* buf_;
    size_t cap_;
    uint32_t crcErrors_ = 0;
};

}  // namespace proto
