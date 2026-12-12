#pragma once
// Runs the protocol over one Transport. Accepts two request encodings on the same link:
//   - binary frames (proto/frame.h) carrying JSON requests (what the host library uses)
//   - plain JSON lines, e.g. typed into a serial terminal (debug mode)
// Replies go back in the encoding the request came in.

#include <ArduinoJson.h>
#include "frame.h"

class Transport;

class Session;

// Implemented by the application: handles one request.
class RequestHandler {
public:
    virtual ~RequestHandler() = default;
    // Fill `resp`. For bulk data, call session.sendData() during the call; the JSON
    // response is sent first if the handler calls session.sendResponse() itself.
    virtual void handle(Session& session, JsonDocument& req, JsonDocument& resp) = 0;
};

class Session {
public:
    Session(Transport& t, RequestHandler& h) : t_(t), h_(h), parser_(rx_, sizeof rx_) {}

    void poll();   // call repeatedly from the protocol task

    // The current peer has spoken the framed protocol (so events and fetch are allowed).
    // Tied to the link generation: a peer that reconnects starts unframed.
    bool framed() const;
    uint16_t seq() const { return seq_; }
    Transport& transport() { return t_; }

    // Sends resp now (normally the session sends it after handle() returns).
    void sendResponse(JsonDocument& resp);
    bool sendData(const uint8_t* payload, size_t len);   // false: not sent / abandoned: stop sending
    void sendEvent(JsonDocument& ev);
    uint32_t crcErrors() const { return parser_.crcErrors(); }
    uint32_t txAbandoned() const { return txAbandoned_; }   // frames cut short: peer stopped reading
    // Activity counters, readable from other tasks (status display).
    uint32_t requestCount() const { return requests_; }
    uint32_t lastRequestMs() const { return lastRequestMs_; }

private:
    void dispatch(const uint8_t* json, size_t len, uint32_t gen);
    void resetInput() { parser_.reset(); lineLen_ = 0; }
    uint32_t rxGen_ = 0;   // link generation the buffered input (parser, line) belongs to
    bool writeAll(const uint8_t* p, size_t n);
    uint32_t gen_ = 0;   // transport link generation the current reply/event belongs to   // false: abandoned (peer stopped reading)
    void sendJson(proto::MsgType type, JsonDocument& doc);

    Transport& t_;
    RequestHandler& h_;
    uint8_t rx_[2048];       // requests are small JSON
    proto::Parser parser_;
    char line_[768];
    size_t lineLen_ = 0;
    uint32_t lastByteMs_ = 0;
    // A frame or line that stalls this long is abandoned (lost bytes, noise on connect).
    static constexpr uint32_t kStallMs = 100;
    bool framed_ = false;
    uint32_t framedGen_ = 0;   // link generation in which framed_ was last set     // encoding of the request being handled
    bool responded_ = false;
    uint16_t seq_ = 0;
    volatile uint32_t requests_ = 0;
    volatile uint32_t lastRequestMs_ = 0;
    uint32_t txAbandoned_ = 0;
    static uint8_t tx_[proto::kMaxPayload + proto::kOverhead];
};
