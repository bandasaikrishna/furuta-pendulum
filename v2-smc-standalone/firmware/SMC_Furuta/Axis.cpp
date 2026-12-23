#include "Axis.h"
#include "Config.h"
#include "Params.h"
#include <math.h>

static const float RAD2DEG = 57.29577951f;

bool Axis::begin(DriverBase *drv) {
    _drv = drv;
    _mux = xSemaphoreCreateMutex();
    _engine.init();
    _stepper = _engine.stepperConnectToPin(PIN_STEP);
    if (!_stepper) return false;
    // park the library's planner task (it is sleeping between its 4 ms runs);
    // plan() does its work from the control task from now on
    TaskHandle_t h = xTaskGetHandle("StepperTask");
    if (h) {
        for (int i = 0; i < 50 && eTaskGetState(h) != eBlocked; i++) delay(1);
        vTaskSuspend(h);
        _ownPlanner = true;
    }
    _stepper->setEnablePin(PIN_EN);
    _stepper->setAutoEnable(false);      // the controller decides when the coils are on
    _stepper->disableOutputs();
    applySettings(true);
    return true;
}

void Axis::applySettings(bool stopped) {
    if (!_stepper) return;
    if (stopped) {
        uint16_t ms = (uint16_t)P.microsteps;
        if (_drv) _drv->setMicrosteps(ms);
        _stepsPerRad = 200.0f * ms / (2.0f * PI);                 // direct drive, 1.8 deg motor
        bool driverInvert = _drv && _drv->invertDirection();
        bool up = (P.motor_dir > 0) != driverInvert;
        _stepper->setDirectionPin(PIN_DIR, up);
        _stepper->setForwardPlanningTimeInMs((uint8_t)P.plan_ms);
        _stepZero = _stepper->getCurrentPosition() - (int32_t)lroundf(_pos * _stepsPerRad);
    }
    if (_drv) {
        _drv->setCurrent_mA((uint16_t)P.current_ma);
        float hz = (P.microsteps > 1 && P.spread_dps > 0) ? P.spread_dps / RAD2DEG * _stepsPerRad : 0.0f;
        _drv->setSpreadThresholdHz(hz);
    }
    _stepper->setAcceleration((int32_t)lroundf(P.accel_dps2 / RAD2DEG * _stepsPerRad));
}

void Axis::setVelocity(float w, float dt) {
    if (!_stepper) return;
    if (!_enabled) { _stepper->enableOutputs(); _enabled = true; }
    _active = true;
    if (P.step_mode >= 1) {           // stream the steps for each 2 ms slot
        _wSent = w;
        streamTick(w, dt);
        _pos += _wSent * dt;
        return;
    }
    float zero = P.zero_band / RAD2DEG;
    float sps = fabsf(w) * _stepsPerRad;
    if (fabsf(w) < zero) {
        if (_dir != 0) { _stepper->stopMove(); _dir = 0; }     // hold torque, no slow steps
        _wSent = 0;
    } else {
        // same call sequence as the stock SMC firmware's runVelocity(), every tick
        int8_t d = w > 0 ? 1 : -1;
        _stepper->setSpeedInMilliHz((uint32_t)lroundf(sps * 1000.0f));
        _stepper->applySpeedAcceleration();
        if (d > 0) _stepper->runForward(); else _stepper->runBackward();
        _dir = d;
        _wSent = w;
    }
    _pos += _wSent * dt;
}

void Axis::release() {
    if (!_stepper) return;
    if (_streamOn) {                  // stop queuing; what is queued (plan_ms) finishes
        _streamOn = false;
        _stopMs = millis();
    }
    if (_active || _dir != 0) {
        _stepper->stopMove();
        _stopMs = millis();
    }
    _dir = 0;
    _wSent = 0;
    _active = false;
}

void Axis::service() {
    if (!_stepper) return;
    if (!_active && _enabled && !_stepper->isRunning() && millis() - _stopMs > (uint32_t)P.hold_ms) {
        _stepper->disableOutputs();
        _enabled = false;
    }
    // While released, the arm may be turned by hand: follow the step count exactly
    // (it does not change, so _pos keeps the last commanded angle).
}

float Axis::stepPosition() const {
    if (!_stepper) return 0;
    return (_stepper->getCurrentPosition() - _stepZero) / _stepsPerRad;
}

void Axis::zero() {
    _pos = 0;
    for (float &h : _hist) h = 0;
    if (_stepper) _stepZero = _stepper->getCurrentPosition();
}

void Axis::syncNudge(float tauS, float dt) {
    // The step count lags the command by the planner look-ahead: compare it with the
    // command from that long ago, and pull the integrated angle by a fraction.
    if (!_stepper) return;
    _hist[_hi] = _pos; _hi = (_hi + 1) & 63;
    int lag = (int)lroundf(P.plan_ms / (dt * 1000.0f)) + 1;
    if (lag > 60) lag = 60;
    float old = _hist[(uint8_t)(_hi - 1 - lag) & 63];
    float err = stepPosition() - old;
    if (fabsf(err) > 1.5f) { _pos += err; for (float &h : _hist) h += err; return; }   // jump: resync
    _pos += err * (dt / tauS);
}

void Axis::snap() {
    if (!_stepper || _stepper->isRunning()) return;
    _pos = stepPosition();
    for (float &h : _hist) h = _pos;
}

void Axis::plan() {
    if (_ownPlanner) _engine.manageSteppers();
}

// Each 2 ms control tick: the commanded position advances by w*dt; the library
// queue is topped up to plan_ms ahead with timed moves of exactly the steps the
// commanded position needs (moveTimed spreads them evenly over the 2 ms slot).
// No speed ramp in between: what the controller asks for is what the motor gets,
// plan_ms later.
void Axis::streamTick(float w, float dt) {
    if (!_streamOn) {
        _cmdSteps = _stepper->getPositionAfterCommandsCompleted();
        _streamOn = true;
    }
    _cmdSteps += (double)w * dt * _stepsPerRad;
    const uint32_t SLOT = 32000;                                   // 2 ms in library ticks (16 MHz)
    uint32_t lead = (uint32_t)P.plan_ms * 16000u;
    uint32_t q = _stepper->ticksInQueue();
    for (int k = 0; k < 6 && q < lead; k++) {
        int32_t n = (int32_t)llround(_cmdSteps) - _stepper->getPositionAfterCommandsCompleted();
        if (n > 120) n = 120;                                      // 60 kHz max
        if (n < -120) n = -120;
        uint32_t act = 0, extra = 0;
        MoveTimedResultCode rc = MoveTimedResultCode::OK;
        for (int r = 0; r < 5; r++) {
            rc = _stepper->moveTimed((int16_t)n, SLOT, &act, true);
            if (rc == MoveTimedResultCode::DirChangePauseInjected || rc == MoveTimedResultCode::DirPin2msPauseAdded) {
                extra += act;
                continue;
            }
            break;
        }
        if (rc != MoveTimedResultCode::OK && rc != MoveTimedResultCode::MoveEmpty) break;   // queue full: next tick
        q += act + extra;
    }
}
