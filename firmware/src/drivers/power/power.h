#pragma once
// Abstract power-management / battery monitor.

#include <math.h>
#include <stdint.h>

struct PowerStatus {
    bool  batteryPresent = false;
    float batteryV = 0;          // volts
    // Values a chip can't measure stay NAN.
    float chargeMa = NAN;        // mA flowing into the battery
    float dischargeMa = NAN;     // mA flowing out of the battery
    bool  charging = false;
    bool  externalPower = false; // USB / VBUS present
    float vbusV = NAN;           // USB / VIN input, volts
    float port5vV = NAN;         // 5 V expansion port (in or out), volts
    float pmicTempC = NAN;       // PMIC die temperature
    int   percentEstimate = -1;  // rough, from voltage; -1 if unknown
};

class Power {
public:
    virtual ~Power() = default;
    virtual const char* name() const = 0;
    virtual bool begin() = 0;
    virtual bool read(PowerStatus& s) = 0;
};
