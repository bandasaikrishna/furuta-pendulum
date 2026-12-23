/*
 * StatusLed.h — non-blocking health indicator for the on-board status LED (D_STAT1).
 *
 * Active-high LED on PIN_LED_STATUS (GPIO2): GPIO -> R_STAT -> LED -> GND.
 * Fully millis()-based, so update() must be called often (every control-loop
 * tick) but never blocks. It only drives the LED; it reads no hardware.
 *
 * Three patterns map onto the controller's motion_state (SMC_STATE_*), chosen
 * for MAX CONTRAST on a dim LED (solid vs slow-blink vs fast-blink, not subtle
 * duty-cycle differences that wash out to "off"):
 *   POSITIONING |
 *   VELOCITY    |-> SOLID ON (100% duty)               = actively moving
 *   HOMING      |    (brightest & steady — unmistakable even at 510 deg/s)
 *   IDLE        -> even ~1 Hz blink (500/500 ms)        = powered, loop alive, ready
 *   FAULT       -> fast ~8 Hz blink (60/60 ms)          = fault latched
 * Before begin() the LED is dark (pre-init).
 *
 * NOTE: brightness is set by R_STAT (1k -> dim). The resistor never affects the
 * blink PATTERN (that is this code); lower it (~470R) only if you want it brighter.
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <Arduino.h>
#include "smc_protocol.h"   // SMC_STATE_*

class StatusLed {
public:
    void begin(uint8_t pin) {
        _pin = pin;
        pinMode(_pin, OUTPUT);
        _on = false;
        digitalWrite(_pin, LOW);
        _lastToggle = millis();
    }

    // Call every loop tick with the latest motion_state. Cheap: at most one
    // digitalWrite when a phase boundary is crossed.
    void update(uint8_t motionState) {
        if (_pin == 0xFF) return;                 // not begun
        const uint32_t now = millis();

        switch (motionState) {
            case SMC_STATE_POSITIONING:
            case SMC_STATE_VELOCITY:
            case SMC_STATE_HOMING:                // SOLID ON = actively moving (brightest,
                _set(true);                       // unmistakable — 100% duty, no flicker)
                break;

            case SMC_STATE_FAULT:                 // fast ~8 Hz blink = fault
                if ((uint32_t)(now - _lastToggle) >= 60) _toggle(now);
                break;

            case SMC_STATE_IDLE:
            default:                              // even ~1 Hz blink (500/500) = alive/idle
                if ((uint32_t)(now - _lastToggle) >= 500) _toggle(now);
                break;
        }
    }

private:
    void _toggle(uint32_t now) { _on = !_on; digitalWrite(_pin, _on ? HIGH : LOW); _lastToggle = now; }
    void _set(bool on)         { if (on != _on) { _on = on; digitalWrite(_pin, on ? HIGH : LOW); _lastToggle = millis(); } }

    uint8_t  _pin = 0xFF;
    bool     _on = false;
    uint32_t _lastToggle = 0;
};

#endif // STATUS_LED_H
