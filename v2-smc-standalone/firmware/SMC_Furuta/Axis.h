/*
 * Axis.h - the arm motor as an ideal velocity actuator (FastAccelStepper).
 *
 * The control task sends one speed per tick. The arm angle the controller uses is
 * integrated from the speeds it SENT (noise-free, and already "in the future" by
 * the step planner's look-ahead, which the delay predictor accounts for); it is
 * slowly pulled onto the real step count so the two never drift apart.
 *
 * There is no encoder on the motor in this build (the SMC's AS5600 reads the
 * pendulum), so lost steps can't be detected: they show up as the arm drifting.
 */
#ifndef FURUTA_AXIS_H
#define FURUTA_AXIS_H

#include <Arduino.h>
#include <FastAccelStepper.h>
#include "DriverBase.h"

class Axis {
public:
    bool begin(DriverBase *drv);
    // Driver current / microsteps / direction / SpreadCycle / ramp / look-ahead from P.
    // Direction, microsteps and look-ahead only change while stopped.
    void applySettings(bool stopped);
    void setVelocity(float radPerSec, float dt);   // signed arm speed
    void release();                                // stop now, coils off after hold_ms
    void service();                                // call every tick (coil release, step sync)

    float position() const { return _pos; }        // integrated command [rad]
    float velocity() const { return _wSent; }      // last speed sent [rad/s]
    float stepPosition() const;                    // real step count [rad]
    void  zero();
    void  syncNudge(float tauS, float dt);         // pull _pos onto the step count
    void  snap();                                  // _pos = step count (while stopped)
    bool  active() const { return _active; }
    bool  ok() const { return _stepper != nullptr; }
    float stepsPerRad() const { return _stepsPerRad; }
    FastAccelStepper *raw() { return _stepper; }     // motor diagnosis only
    // Step planning runs HERE, called by the control task right after it sets the
    // speed, instead of in the library's own background task: one task only ever
    // touches the stepper, so a speed change can never collide with the planner.
    void plan();
    bool ownPlanner() const { return _ownPlanner; }
    void lock()   { if (_mux) xSemaphoreTake(_mux, portMAX_DELAY); }
    void unlock() { if (_mux) xSemaphoreGive(_mux); }
    void forgetMotion() { _dir = 0; _active = false; _streamOn = false; _enabled = true; _stopMs = millis(); snapNow(); }
    void snapNow() { _pos = stepPosition(); for (float &h : _hist) h = _pos; }

private:
    FastAccelStepperEngine _engine;
    FastAccelStepper *_stepper = nullptr;
    DriverBase *_drv = nullptr;
    float _stepsPerRad = 1;
    float _pos = 0, _wSent = 0;
    int32_t _stepZero = 0;
    int8_t _dir = 0;                 // -1 / 0 / +1 of the running motion
    bool _active = false, _enabled = false, _ownPlanner = false, _streamOn = false;
    double _cmdSteps = 0;                 // streamed: commanded position in steps
    void streamTick(float w, float dt);
    SemaphoreHandle_t _mux = nullptr;
    uint32_t _stopMs = 0;
    float _hist[64] = {0};           // _pos history for the step-count comparison
    uint8_t _hi = 0;
};

#endif
