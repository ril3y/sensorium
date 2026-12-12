#include "session.h"
#include <Arduino.h>
#include "transport.h"

uint8_t Session::tx_[proto::kMaxPayload + proto::kOverhead];

void Session::poll() {
    uint8_t buf[256];
    int n = t_.available();
    if (n <= 0) {
        if ((!parser_.idle() || lineLen_) && millis() - lastByteMs_ > kStallMs) {
            parser_.reset();
            lineLen_ = 0;
        }
        return;
    }
    lastByteMs_ = millis();
    n = t_.read(buf, n > (int)sizeof buf ? sizeof buf : n);
    for (int i = 0; i < n; ++i) {
        uint8_t b = buf[i];
        // Inside a JSON line, bytes belong to the line.
        if (lineLen_ == 0 && (parser_.push(b) || !parser_.idle())) {
            if (!parser_.idle()) continue;
            // push() returned true: a full frame is ready.
            if (parser_.type() == proto::MsgType::Request) {
                framed_ = true;
                seq_ = parser_.seq();
                dispatch(parser_.payload(), parser_.length());
            }
            continue;
        }
        if (b == '\n' || b == '\r') {
            if (lineLen_ && line_[0] == '{') {
                framed_ = false;
                seq_ = 0;
                dispatch((const uint8_t*)line_, lineLen_);
            }
            lineLen_ = 0;
        } else if (lineLen_ || b == '{') {
            if (lineLen_ < sizeof line_ - 1) line_[lineLen_++] = (char)b;
            else lineLen_ = 0;   // overlong line: drop it
        }
    }
}

void Session::dispatch(const uint8_t* json, size_t len) {
    JsonDocument req, resp;
    lastRequestMs_ = millis();
    requests_ = requests_ + 1;
    DeserializationError err = deserializeJson(req, json, len);
    responded_ = false;
    gen_ = t_.linkGeneration();   // this reply (and any fetch data) is for this peer only
    if (err) {
        resp["ok"] = false;
        resp["error"] = String("bad json: ") + err.c_str();
    } else {
        if (!req["id"].isNull()) resp["id"] = req["id"];
        resp["cmd"] = req["cmd"];
        h_.handle(*this, req, resp);
    }
    if (!responded_) sendResponse(resp);
}

void Session::sendResponse(JsonDocument& resp) {
    responded_ = true;
    sendJson(proto::MsgType::Response, resp);
}

void Session::sendEvent(JsonDocument& ev) {
    gen_ = t_.linkGeneration();
    sendJson(proto::MsgType::Event, ev);
}

void Session::sendJson(proto::MsgType type, JsonDocument& doc) {
    size_t need = measureJson(doc);
    if (need > proto::kMaxPayload) {
        JsonDocument e;
        if (!doc["id"].isNull()) e["id"] = doc["id"];
        e["ok"] = false;
        e["error"] = "response too large; request fewer bins/outputs";
        need = measureJson(e);
        size_t n = serializeJson(e, (char*)tx_ + proto::kHeaderLen, proto::kMaxPayload);
        if (framed_) writeAll(tx_, proto::encode(tx_, type, seq_, tx_ + proto::kHeaderLen, n));
        else { writeAll(tx_ + proto::kHeaderLen, n); writeAll((const uint8_t*)"\n", 1); }
        return;
    }
    size_t n = serializeJson(doc, (char*)tx_ + proto::kHeaderLen, proto::kMaxPayload);
    if (framed_) {
        writeAll(tx_, proto::encode(tx_, type, seq_, tx_ + proto::kHeaderLen, n));
    } else {
        writeAll(tx_ + proto::kHeaderLen, n);
        writeAll((const uint8_t*)"\n", 1);
    }
}

bool Session::sendData(const uint8_t* payload, size_t len) {
    if (!framed_ || len > proto::kMaxPayload) return false;
    return writeAll(tx_, proto::encode(tx_, proto::MsgType::Data, seq_, payload, len));
}

bool Session::writeAll(const uint8_t* p, size_t n) {
    // Transports block until the link takes the bytes; a 0 means nothing moved. If nothing
    // moves for 2 s the peer is gone: drop the rest of the frame (the host's decoder resyncs
    // on the next frame) rather than freeze every link behind this one.
    size_t chunk = t_.maxWrite();
    uint32_t idleSince = 0;
    bool idle = false;
    while (n) {
        if (t_.linkGeneration() != gen_) { txAbandoned_++; return false; }   // peer changed
        size_t w = t_.write(p, n < chunk ? n : chunk);
        if (w == 0) {
            if (!idle) { idle = true; idleSince = millis(); }
            else if (millis() - idleSince > 2000) { txAbandoned_++; return false; }
            vTaskDelay(1);
            continue;
        }
        idle = false;
        p += w;
        n -= w;
    }
    return true;
}
