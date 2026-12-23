/*
 * DriverA4988.h — A4988 stepper driver (logic-pin microstepping, no comms).
 *
 * Microstepping is set by the MS1/MS2/MS3 logic pins (1,2,4,8,16 only). RST must
 * be held HIGH for the driver to step (SLEEP is assumed tied HIGH / jumpered to
 * RST on the breakout). The A4988 has no serial/SPI link, so current is set by
 * the board's VREF trimpot — NOT in software (setCurrent_mA is a no-op) — and
 * there is no stall/DIAG feedback.
 */
#ifndef DRIVER_A4988_H
#define DRIVER_A4988_H

#include "DriverBase.h"

class DriverA4988 : public DriverBase {
public:
    DriverA4988(uint8_t ms1Pin, uint8_t ms2Pin, uint8_t ms3Pin, uint8_t rstPin)
        : _ms1(ms1Pin), _ms2(ms2Pin), _ms3(ms3Pin), _rst(rstPin) {}

    bool begin() override;
    void setCurrent_mA(uint16_t) override {}          // VREF trimpot; not software-settable
    void setMicrosteps(uint16_t microsteps) override;
    bool comOk() override { return true; }            // no link to fail
    uint8_t readFlags() override { return 0; }        // no DIAG/StallGuard
    uint16_t actualMicrosteps() override { return _microsteps; }  // echo (no readback)
    bool invertDirection() override { return true; }  // A4988 board spins opposite to TMC
    const char *name() const override { return "A4988"; }

private:
    uint8_t _ms1, _ms2, _ms3, _rst;
    uint16_t _microsteps = 16;
};

#endif // DRIVER_A4988_H
