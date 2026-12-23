/*
 * DriverTMC2209.h — TMC2209 over UART (TMCStepper library).
 * Ports the proven configuration from the original firmware.
 */
#ifndef DRIVER_TMC2209_H
#define DRIVER_TMC2209_H

#include <HardwareSerial.h>
#include <TMCStepper.h>
#include "DriverBase.h"

class DriverTMC2209 : public DriverBase {
public:
    DriverTMC2209(HardwareSerial &uart, uint8_t rxPin, uint8_t txPin,
                  uint8_t spreadPin, uint8_t ad0Pin, uint8_t ad1Pin,
                  float rSense, uint8_t addr);

    bool begin() override;
    void setCurrent_mA(uint16_t ma) override;
    void setMicrosteps(uint16_t microsteps) override;
    bool comOk() override;
    uint8_t readFlags() override;
    void poll() override;
    uint16_t actualMicrosteps() override;
    void setSpreadThresholdHz(float stepHz) override;
    uint16_t estimatedCurrent_mA() override;
    uint16_t stallLoad() override;
    const char *name() const override { return "TMC2209"; }

    bool diag(uint32_t &ioin, uint32_t &drvStatus, uint8_t &gstat, uint16_t &mscnt) override;
private:
    HardwareSerial &_uart;
    TMC2209Stepper  _drv;
    uint8_t _rxPin, _txPin, _spreadPin, _ad0Pin, _ad1Pin;
    float   _rSense;
    bool    _comOk = false;

    // Cached diagnostics, refreshed one register at a time by poll() so the hot
    // control loop never blocks on a UART read (see DriverBase::poll).
    uint8_t  _pollStep   = 0;
    uint32_t _lastPollMs = 0;
    bool     _cOt = false, _cOla = false, _cOlb = false, _cVsense = false;
    uint8_t  _cCs = 0;
    uint16_t _cSG = 0;
};

#endif // DRIVER_TMC2209_H
