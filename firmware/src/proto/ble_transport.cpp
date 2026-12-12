#include "ble_transport.h"

#if M5_HAS_BLE

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_mac.h>
#include <freertos/stream_buffer.h>

namespace {

constexpr size_t kRxBufBytes = 4096;
constexpr uint32_t kNotifyRetryMs = 1000;   // give up on a stalled notify (peer gone / not subscribed)

StreamBufferHandle_t rxBuf = nullptr;       // NimBLE host task writes, protocol task reads
volatile uint32_t rxDroppedBytes = 0;
NimBLECharacteristic* txChar = nullptr;
volatile uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
volatile uint16_t peerMtu = 23;
volatile uint32_t connGen = 0;   // bumped on every connect and disconnect
// Held by the connect/disconnect callbacks (NimBLE host task) while they change the link, and
// by a send while it checks the generation and queues the notify. NimBLE only reuses a
// handle for a new peer after the old peer's disconnect callback has run, which bumps
// connGen under this lock, so a send that passed the check cannot reach the new peer.
SemaphoreHandle_t linkMtx = nullptr;
struct LinkLock {
    LinkLock() { xSemaphoreTake(linkMtx, portMAX_DELAY); }
    ~LinkLock() { xSemaphoreGive(linkMtx); }
};

class ServerCb : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
        {
            LinkLock lk;
            connHandle = info.getConnHandle();
            peerMtu = 23;
            connGen = connGen + 1;
        }
        // Larger link-layer packets (Data Length Extension, 27 -> 251 bytes) and a short
        // connection interval (7.5-15 ms); the central has the final say on both.
        s->setDataLen(info.getConnHandle(), 251);
        s->updateConnParams(info.getConnHandle(), 6, 12, 0, 400);
    }
    void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override {
        {
            LinkLock lk;
            connHandle = BLE_HS_CONN_HANDLE_NONE;
            peerMtu = 23;
            connGen = connGen + 1;
        }
        if (rxBuf) xStreamBufferReset(rxBuf);
        NimBLEDevice::startAdvertising();
    }
    void onMTUChange(uint16_t mtu, NimBLEConnInfo&) override { peerMtu = mtu; }
};

class RxCb : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, NimBLEConnInfo&) override {
        NimBLEAttValue v = c->getValue();
        // Can't block the NimBLE host task. If the buffer is full (many requests queued behind
        // a long command), the rest is dropped and counted: the broken frame fails its CRC,
        // and the host's request times out and can be retried.
        if (!v.size()) return;
        size_t sent = xStreamBufferSend(rxBuf, v.data(), v.size(), 0);
        if (sent < v.size()) rxDroppedBytes = rxDroppedBytes + (v.size() - sent);
    }
};

ServerCb serverCb;
RxCb rxCb;

}  // namespace

bool BleTransport::begin() {
    rxBuf = xStreamBufferCreate(kRxBufBytes, 1);
    linkMtx = xSemaphoreCreateMutex();
    if (!rxBuf || !linkMtx) return false;

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(devName_, sizeof devName_, "%s-%02X%02X", prefix_, mac[4], mac[5]);

    NimBLEDevice::init(devName_);
    NimBLEDevice::setMTU(517);
    NimBLEDevice::setPower(9);   // dBm

    NimBLEServer* srv = NimBLEDevice::createServer();
    srv->setCallbacks(&serverCb);
    NimBLEService* svc = srv->createService(ble_uuid::kService);
    txChar = svc->createCharacteristic(ble_uuid::kTx, NIMBLE_PROPERTY::NOTIFY);
    NimBLECharacteristic* rx =
        svc->createCharacteristic(ble_uuid::kRx, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    rx->setCallbacks(&rxCb);

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(ble_uuid::kService);
    adv->setName(devName_);
    adv->enableScanResponse(true);
    // Advertising interval stays at the NimBLE default. Tried 400-600 ms to save power: macOS
    // then never got the scan response (no name) and failed to find the device to connect.
    return adv->start();
}

bool BleTransport::connected() const { return connHandle != BLE_HS_CONN_HANDLE_NONE; }
uint32_t BleTransport::rxDropped() const { return rxDroppedBytes; }
uint32_t BleTransport::linkGeneration() const { return connGen; }
uint16_t BleTransport::mtu() const { return peerMtu; }

int BleTransport::available() { return rxBuf ? (int)xStreamBufferBytesAvailable(rxBuf) : 0; }

int BleTransport::read(uint8_t* buf, size_t len) {
    return rxBuf ? (int)xStreamBufferReceive(rxBuf, buf, len, 0) : 0;
}

size_t BleTransport::maxWrite() const { return peerMtu > 3 ? peerMtu - 3 : 20; }

size_t BleTransport::write(const uint8_t* buf, size_t len) { return writeFor(connGen, buf, len); }

size_t BleTransport::writeFor(uint32_t gen, const uint8_t* buf, size_t len) {
    // Each attempt checks the generation and queues the notify under linkMtx, so it is
    // atomic with connect/disconnect: a chunk for one peer never reaches the next, even when
    // NimBLE reuses the handle value. The retry wait happens outside the lock.
    if (!linkMtx) return len;
    uint32_t start = millis();
    for (;;) {
        bool sent;
        size_t n;
        {
            LinkLock lk;
            if (connGen != gen) return 0;                         // link changed: the session abandons
            if (connHandle == BLE_HS_CONN_HANDLE_NONE) return len;   // nobody listening: discard
            n = len < maxWrite() ? len : maxWrite();
            // notify() fails while the controller's buffers are full; retry below.
            sent = txChar->notify(buf, n, connHandle);
        }
        if (sent) return n;
        if (millis() - start > kNotifyRetryMs) return 0;   // stalled: the session gives up on the frame
        vTaskDelay(1);
    }
}

#endif  // M5_HAS_BLE
