#pragma once
// BLE GATT link: a Nordic-UART-style service with one write characteristic (host -> device)
// and one notify characteristic (device -> host) carrying the same byte stream as serial.
// No pairing: the host scans, connects and subscribes. Board-independent; compiled on any
// chip whose SDK has Bluetooth enabled (define M5_DISABLE_BLE to leave it out).

#include <sdkconfig.h>
#include "transport.h"

#if defined(CONFIG_BT_ENABLED) && !defined(M5_DISABLE_BLE)
#define M5_HAS_BLE 1
#else
#define M5_HAS_BLE 0
#endif

#if M5_HAS_BLE

namespace ble_uuid {
// Nordic UART Service UUIDs, so generic BLE UART apps can talk JSON lines to the device.
constexpr const char* kService = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr const char* kRx      = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // host writes
constexpr const char* kTx      = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // device notifies
}  // namespace ble_uuid

class BleTransport : public Transport {
public:
    // Advertised name is "<namePrefix>-XXXX" (last two bytes of the BT MAC).
    explicit BleTransport(const char* namePrefix = "sensorium") : prefix_(namePrefix) {}

    const char* name() const override { return "ble"; }
    bool begin() override;
    bool connected() const override;
    bool reportsConnection() const override { return true; }
    int available() override;
    int read(uint8_t* buf, size_t len) override;
    size_t write(const uint8_t* buf, size_t len) override;
    size_t writeFor(uint32_t gen, const uint8_t* buf, size_t len) override;
    size_t maxWrite() const override;
    uint32_t rxDropped() const override;
    uint32_t linkGeneration() const override;

    const char* deviceName() const { return devName_; }
    uint16_t mtu() const;

private:
    const char* prefix_;
    char devName_[32] = {};
};

#endif  // M5_HAS_BLE
