#include "DriverTMC5160.h"
#include "Config.h"  // TMC_FCLK

// Software-SPI constructor: (CS, RSENSE, MOSI, MISO, SCK).
DriverTMC5160::DriverTMC5160(uint8_t csPin, uint8_t sckPin, uint8_t mosiPin,
                             uint8_t misoPin, float rSense)
    : _drv(csPin, rSense, mosiPin, misoPin, sckPin), _rSense(rSense) {}

bool DriverTMC5160::begin() {
    _drv.begin();
    _drv.toff(4);
    _drv.blank_time(24);
    _drv.microsteps(16);          // real value set later via setMicrosteps()
    _drv.en_pwm_mode(true);       // StealthChop base (so TPWMTHRS gives the hybrid)
    _drv.pwm_autoscale(true);

    // One microstep per STEP pulse (dedge=1 would double open-loop motion; see the
    // TMC2209 driver for the full explanation).
    bool wasDedge = _drv.dedge();
    _drv.dedge(false);
    Serial.printf("[SMC] TMC5160 dedge was %d -> forced 0 (1 microstep/pulse)\n", wasDedge);

    // Comms heuristic: a live SPI link returns a plausible GCONF (we just wrote
    // en_pwm_mode); a dead link reads all-zeros or all-ones.
    uint32_t g = _drv.GCONF();
    _comOk = (g != 0x00000000u && g != 0xFFFFFFFFu);
    return _comOk;
}

void DriverTMC5160::setCurrent_mA(uint16_t ma) {
    _drv.rms_current(ma);
}

void DriverTMC5160::setMicrosteps(uint16_t microsteps) {
    // Like TMC2209: the library expects 0 for full-step (MRES=8).
    _drv.microsteps(microsteps <= 1 ? 0 : microsteps);
}

bool DriverTMC5160::comOk() {
    // Cached; refreshed incrementally by poll(). A live GCONF read here would block
    // the real-time loop and starve the encoder wrap-tracker at speed.
    return _comOk;
}

uint8_t DriverTMC5160::readFlags() {
    uint8_t flags = 0;
    if (!_comOk) { flags |= SMC_DF_UART_FAIL; return flags; }
    if (_cOt)             flags |= SMC_DF_OVERTEMP;
    if (_cOla || _cOlb)   flags |= SMC_DF_OPEN_LOAD;
    // StallGuard on TMC5160 (SPI DRV_STATUS) is a later tuning task.
    return flags;
}

// Refresh ONE cached register per throttled step (round-robin), one short SPI
// transaction each, so the encoder poll in MotorController::update() is never delayed
// by a blocking status burst. See DriverTMC2209::poll for the full rationale.
void DriverTMC5160::poll() {
    uint32_t now = millis();
    if ((uint32_t)(now - _lastPollMs) < TMC_POLL_STEP_MS) return;
    _lastPollMs = now;
    switch (_pollStep) {
        case 0: _cOt  = _drv.ot();             break;
        case 1: _cOla = _drv.ola();            break;
        case 2: _cOlb = _drv.olb();            break;
        case 3: _cCs  = _drv.cs_actual();      break;
        case 4: _cSG  = _drv.sg_result();      break;
        case 5: _cGS  = _drv.GLOBAL_SCALER();  break;
        case 6: {
            uint32_t g = _drv.GCONF();
            _comOk = (g != 0x00000000u && g != 0xFFFFFFFFu);
            break;
        }
    }
    if (++_pollStep > 6) _pollStep = 0;
}

uint16_t DriverTMC5160::actualMicrosteps() {
    if (!comOk()) return 0;
    uint16_t ms = _drv.microsteps();
    return ms == 0 ? 1 : ms;   // normalize full-step to 1
}

void DriverTMC5160::setSpreadThresholdHz(float stepHz) {
    if (stepHz <= 0.0f) { _drv.TPWMTHRS(0); return; }
    float tp = TMC_FCLK / stepHz;
    uint32_t v = (tp > 1048575.0f) ? 1048575u : (uint32_t)tp;
    _drv.TPWMTHRS(v);
}

uint16_t DriverTMC5160::stallLoad() {
    // StallGuard2 load result (DRV_STATUS.SG_RESULT, 0..1023). Meaningful while
    // moving; needs SGT/sfilt tuning for a sharp stall edge. Cached (poll()).
    return _comOk ? _cSG : 0;
}

uint16_t DriverTMC5160::estimatedCurrent_mA() {
    // Actual regulated per-phase RMS from the (cached) applied current scale:
    //   I_rms = (CS+1)/32 * (GLOBALSCALER/256) * (V_FS / R_sense) / sqrt(2)
    // V_FS = 0.325 V for the TMC5160 (no vsense bit; GLOBALSCALER is the fine scale).
    if (!_comOk) return 0;
    uint16_t gs = _cGS ? _cGS : 256;   // 0 encodes full scale
    float irms = ((_cCs + 1.0f) / 32.0f) * ((float)gs / 256.0f)
                 * (0.325f / _rSense) / 1.41421f;
    return (uint16_t)(irms * 1000.0f);
}
