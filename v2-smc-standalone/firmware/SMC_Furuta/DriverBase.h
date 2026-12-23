/*
 * DriverBase.h — abstract stepper-driver interface.
 *
 * FastAccelStepper generates STEP/DIR pulses regardless of driver. This
 * interface abstracts the *configuration* differences (current, microstepping,
 * status) so MotorController is driver-agnostic. Concrete classes:
 *   - DriverTMC2209 (UART)          — implemented
 *   - DriverTMC5160 (SPI)           — multi-driver phase
 *   - DriverA4988  (logic MS pins)  — multi-driver phase
 */
#ifndef DRIVER_BASE_H
#define DRIVER_BASE_H

#include <Arduino.h>
#include "smc_protocol.h"

class DriverBase {
public:
    virtual ~DriverBase() {}

    // One-time init. Returns false if the driver is expected to talk back
    // (UART/SPI) and did not respond.
    virtual bool begin() = 0;

    virtual void setCurrent_mA(uint16_t ma) = 0;
    virtual void setMicrosteps(uint16_t microsteps) = 0;

    // True if the driver communication link is healthy (always true for A4988).
    virtual bool comOk() = 0;

    // SmcDriverFlags bitfield (stall / overtemp / open-load / uart-fail).
    virtual uint8_t readFlags() = 0;

    // Incremental, bus-light status refresh. The real-time control loop calls this
    // once per iteration; UART/SPI drivers do AT MOST ONE short transaction per call
    // (round-robin) and cache the result, so readFlags()/stallLoad()/
    // estimatedCurrent_mA()/comOk() return instantly and never stall the loop that
    // polls the encoder. Default: no-op (A4988 has no bus to read).
    virtual void poll() {}

    // Optional driver-side current estimate in mA (0 if unsupported).
    virtual uint16_t estimatedCurrent_mA() { return 0; }

    // TMC StallGuard load reading (SG_RESULT, 0..1023; higher = less load, falls
    // toward 0 as mechanical load rises). 0 if unsupported (A4988).
    virtual uint16_t stallLoad() { return 0; }

    // Microstep setting actually read back from the driver (0 if unknown/not
    // reported). For logic-pin drivers (A4988) this echoes the configured value.
    virtual uint16_t actualMicrosteps() { return 0; }

    // Switch StealthChop->SpreadCycle above the given STEP frequency (Hz).
    // <=0 keeps StealthChop at all speeds. No-op for drivers without the feature.
    virtual void setSpreadThresholdHz(float stepHz) { (void)stepHz; }

    // True if this driver board rotates the motor opposite to the encoder's
    // positive direction for a "forward" DIR (motor-phase convention differs per
    // breakout). The controller inverts the DIR polarity so closed loop tracks.
    virtual bool invertDirection() { return false; }

    // Furuta firmware diagnosis: raw IOIN / DRV_STATUS / GSTAT / MSCNT (false = n/a)
    virtual bool diag(uint32_t &ioin, uint32_t &drvStatus, uint8_t &gstat, uint16_t &mscnt) {
        (void)ioin; (void)drvStatus; (void)gstat; (void)mscnt; return false;
    }
    virtual const char *name() const = 0;
};

#endif // DRIVER_BASE_H
