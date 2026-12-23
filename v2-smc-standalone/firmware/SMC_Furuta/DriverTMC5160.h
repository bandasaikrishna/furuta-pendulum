/*
 * DriverTMC5160.h — TMC5160 over software SPI (TMCStepper library).
 *
 * Socket SPI pins per the driver table: CS=GPIO18, SCK=GPIO5, MOSI=GPIO6,
 * MISO=GPIO7. Software (bit-bang) SPI is used so no hardware SPI peripheral needs
 * routing — config traffic is infrequent. Mirrors DriverTMC2209 (current,
 * microsteps, StealthChop base + TPWMTHRS hybrid) over SPI instead of UART.
 */
#ifndef DRIVER_TMC5160_H
#define DRIVER_TMC5160_H

#include <TMCStepper.h>
#include "DriverBase.h"

class DriverTMC5160 : public DriverBase {
public:
    DriverTMC5160(uint8_t csPin, uint8_t sckPin, uint8_t mosiPin, uint8_t misoPin,
                  float rSense);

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
    const char *name() const override { return "TMC5160"; }

private:
    TMC5160Stepper _drv;
    float _rSense;
    bool  _comOk = false;

    // Cached diagnostics, refreshed one register at a time by poll() so the hot
    // control loop never blocks on an SPI read (see DriverBase::poll).
    uint8_t  _pollStep   = 0;
    uint32_t _lastPollMs = 0;
    bool     _cOt = false, _cOla = false, _cOlb = false;
    uint8_t  _cCs = 0;
    uint16_t _cSG = 0, _cGS = 256;
};

#endif // DRIVER_TMC5160_H
