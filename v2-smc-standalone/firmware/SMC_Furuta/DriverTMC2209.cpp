#include "DriverTMC2209.h"
#include "Config.h"  // TMC_FCLK

DriverTMC2209::DriverTMC2209(HardwareSerial &uart, uint8_t rxPin, uint8_t txPin,
                             uint8_t spreadPin, uint8_t ad0Pin, uint8_t ad1Pin,
                             float rSense, uint8_t addr)
    : _uart(uart), _drv(&uart, rSense, addr),
      _rxPin(rxPin), _txPin(txPin), _spreadPin(spreadPin),
      _ad0Pin(ad0Pin), _ad1Pin(ad1Pin), _rSense(rSense) {}

bool DriverTMC2209::begin() {
    // Socket pins owned by this driver: AD0/AD1 select the UART address (both LOW
    // => address 0); the SPREAD pin is held LOW (chopper is managed over UART);
    // RX/TX are the UART.
    pinMode(_ad0Pin, OUTPUT); digitalWrite(_ad0Pin, LOW);
    pinMode(_ad1Pin, OUTPUT); digitalWrite(_ad1Pin, LOW);
    pinMode(_spreadPin, OUTPUT); digitalWrite(_spreadPin, LOW);
    _uart.begin(115200, SERIAL_8N1, _rxPin, _txPin);

    _drv.begin();
    _drv.I_scale_analog(false);   // ignore external VREF; use UART current setting
    _drv.toff(4);
    _drv.blank_time(24);
    _drv.microsteps(16);          // real value set later via setMicrosteps()
    _drv.mstep_reg_select(true);  // microsteps set over UART, not MS pins
    _drv.pwm_autoscale(true);
    _drv.en_spreadCycle(false);   // StealthChop

    // One microstep per STEP pulse. With dedge=1 the driver steps on BOTH pulse
    // edges, so FastAccelStepper's N pulses become 2N microsteps -> the motor moves
    // 2x the commanded angle (hidden by closed loop, but doubles open-loop moves and
    // the homing seek speed). Force it off and report the value we found.
    bool wasDedge = _drv.dedge();
    _drv.dedge(false);
    Serial.printf("[SMC] TMC2209 dedge was %d -> forced 0 (1 microstep/pulse)\n", wasDedge);

    // Enable StallGuard4 measurement so SG_RESULT is live at our low seek speeds
    // (host reads it as telemetry.stall_load). TCOOLTHRS large => active down to
    // low velocity; CoolStep stays off (SEMIN=0), so this only affects the reading.
    _drv.TCOOLTHRS(0xFFFFF);

    _comOk = (_drv.version() != 0);
    return _comOk;
}

void DriverTMC2209::setCurrent_mA(uint16_t ma) {
    _drv.rms_current(ma);
}

void DriverTMC2209::setMicrosteps(uint16_t microsteps) {
    // TMCStepper's setter expects 0 for full-step (MRES=8); anything not in its
    // {0,2,4,...,256} switch is silently ignored. Our config/kinematics use 1
    // for full-step, so translate 1 (or 0) -> 0 here.
    _drv.microsteps(microsteps <= 1 ? 0 : microsteps);
}

uint16_t DriverTMC2209::actualMicrosteps() {
    // Reads MRES back from CHOPCONF. The library reports full-step (MRES=8) as
    // 0; normalize to 1 to match our convention. 0 is reserved for "unknown"
    // (driver not answering).
    if (!comOk()) return 0;
    uint16_t ms = _drv.microsteps();
    return ms == 0 ? 1 : ms;
}

bool DriverTMC2209::comOk() {
    // Cached; refreshed incrementally by poll(). A live version() read here would
    // block the real-time loop and starve the encoder wrap-tracker at speed.
    return _comOk;
}

uint8_t DriverTMC2209::readFlags() {
    uint8_t flags = 0;
    if (!_comOk) flags |= SMC_DF_UART_FAIL;
    // No DIAG pin in this socket mapping (GPIO7 is the SPREAD line); stall is
    // detected by the encoder-based supervisor instead. Values are cached (poll()).
    else {
        if (_cOt)             flags |= SMC_DF_OVERTEMP;
        if (_cOla || _cOlb)   flags |= SMC_DF_OPEN_LOAD;
    }
    return flags;
}

// Refresh ONE cached register per throttled step (round-robin). Called every control
// loop iteration; each step is a single short UART transaction so the encoder poll in
// MotorController::update() is never delayed by more than one read. A blocking burst
// of all these reads at once used to starve the AS5600 wrap-tracker and cap closed-
// loop speed on the TMC2209 (missed wrap -> negative velocity -> false VEL fault).
void DriverTMC2209::poll() {
    uint32_t now = millis();
    if ((uint32_t)(now - _lastPollMs) < TMC_POLL_STEP_MS) return;
    _lastPollMs = now;
    switch (_pollStep) {
        case 0: _cOt     = _drv.ot();            break;  // overtemp
        case 1: _cOla    = _drv.ola();           break;  // open load A
        case 2: _cOlb    = _drv.olb();           break;  // open load B
        case 3: _cCs     = _drv.cs_actual();     break;  // applied current scale
        case 4: _cSG     = _drv.SG_RESULT();     break;  // StallGuard4 load
        case 5: _cVsense = _drv.vsense();        break;  // current-scale full-scale sel
        case 6: _comOk   = (_drv.version() != 0);break;  // link health
    }
    if (++_pollStep > 6) _pollStep = 0;
}

void DriverTMC2209::setSpreadThresholdHz(float stepHz) {
    // TPWMTHRS compares against TSTEP (= FCLK / step_freq). SpreadCycle engages
    // when TSTEP < TPWMTHRS, i.e. above step_freq = FCLK / TPWMTHRS. So
    // TPWMTHRS = FCLK / stepHz. 0 => StealthChop at all speeds.
    if (stepHz <= 0.0f) { _drv.TPWMTHRS(0); return; }
    float tp = TMC_FCLK / stepHz;
    uint32_t v = (tp > 1048575.0f) ? 1048575u : (uint32_t)tp;   // 20-bit register
    _drv.TPWMTHRS(v);
}

uint16_t DriverTMC2209::stallLoad() {
    // StallGuard4 load result (0..1023). Higher = lightly loaded; falls toward 0
    // as mechanical load rises. Meaningful only while the motor is moving. Cached.
    return _comOk ? _cSG : 0;
}

uint16_t DriverTMC2209::estimatedCurrent_mA() {
    if (!_comOk) return 0;
    // Derived from the cached TMC current-scale register (matches original telemetry).
    float v_fs = _cVsense ? 0.180f : 0.325f;
    float amps = ((_cCs + 1.0f) / 32.0f) * (v_fs / (_rSense + 0.02f)) / 1.414f;
    return (uint16_t)(amps * 1000.0f);
}

bool DriverTMC2209::diag(uint32_t &ioin, uint32_t &drvStatus, uint8_t &gstat, uint16_t &mscnt) {
    if (_drv.version() == 0) return false;
    ioin = _drv.IOIN();
    drvStatus = _drv.DRV_STATUS();
    gstat = _drv.GSTAT();
    mscnt = _drv.MSCNT();
    return true;
}
