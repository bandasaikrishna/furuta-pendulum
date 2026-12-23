#include "Params.h"
#include <Preferences.h>
#include <string.h>
#include <math.h>

FurutaParams P;
volatile uint8_t Params::changedFlags = 0;

// Defaults: the v1 build's tuning (ESP32-S3 + SMC over CAN), which balanced the same
// pendulum. delay_ms is lower: there is no CAN hop and no second step planner now.
static const ParamDef TABLE[] = {
    {"k0", &P.k[0], -12.62f, -500, 500, PF_NONE, "LQR gain: arm angle"},
    {"k1", &P.k[1], -9.01f, -500, 500, PF_NONE, "LQR gain: arm speed"},
    {"k2", &P.k[2], -273.7f, -5000, 5000, PF_NONE, "LQR gain: pendulum angle"},
    {"k3", &P.k[3], -38.09f, -1000, 1000, PF_NONE, "LQR gain: pendulum rate"},
    {"kc0", &P.kc[0], -12.62f, -500, 500, PF_NONE, "catch gain (1 s after a swing-up): arm angle"},
    {"kc1", &P.kc[1], -10.23f, -500, 500, PF_NONE, "catch gain: arm speed"},
    {"kc2", &P.kc[2], -292.4f, -5000, 5000, PF_NONE, "catch gain: pendulum angle"},
    {"kc3", &P.kc[3], -40.72f, -1000, 1000, PF_NONE, "catch gain: pendulum rate"},
    {"delay_ms", &P.delay_ms, 15.0f, 0, 80, PF_NONE, "command->motion delay compensated by the predictor [ms]"},
    {"thd_lpf_hz", &P.thd_lpf_hz, 20.0f, 5, 200, PF_NONE, "pendulum-rate filter [Hz]"},
    {"notch_hz", &P.notch_hz, 10.0f, 0, 100, PF_NONE, "notch on the balance command at the arm vibration [Hz], 0 = off"},
    {"notch_q", &P.notch_q, 0.8f, 0.3f, 10, PF_NONE, "notch width (lower = wider)"},
    {"u_max", &P.u_max, 300.0f, 10, 1000, PF_NONE, "arm acceleration limit [rad/s^2]"},
    {"w_max", &P.w_max, 35.0f, 1, 80, PF_NONE, "arm speed limit [rad/s]"},
    {"catch_deg", &P.catch_deg, 8.0f, 2, 30, PF_NONE, "'b': take over this close to the learned upright [deg]"},
    {"fall_deg", &P.fall_deg, 45.0f, 10, 90, PF_NONE, "stop when the pendulum falls past this [deg]"},
    {"arm_limit", &P.arm_limit, 150.0f, 30, 170, PF_NONE, "cable safety: stop beyond this arm angle [deg]"},
    {"trim_tau", &P.trim_tau, 4.0f, 0.5f, 60, PF_NONE, "upright-offset learning time constant [s]"},
    {"arm_hold_ki", &P.arm_hold_ki, 0.015f, 0, 0.2f, PF_NONE, "slowly brings the arm back to its reference"},
    {"pend_le", &P.pend_le, 0.19f, 0.05f, 1.0f, PF_PRED, "equivalent pendulum length J/(m*l) [m] (predictor model)"},
    {"arm_r", &P.arm_r, 0.1455f, 0.05f, 0.5f, PF_PRED, "motor axis -> pendulum beam centre [m] (predictor model)"},
    {"arm_eff", &P.arm_eff, 1.0f, 0.3f, 1.5f, PF_PRED, "arm strength measured by 'lag' (predictor model)"},
    {"move_speed", &P.move_speed, 45.0f, 5, 180, PF_NONE, "default speed of a / j moves [deg/s]"},
    {"move_spd_max", &P.move_speed_max, 90.0f, 5, 360, PF_NONE, "fastest allowed a / j speed [deg/s]"},
    {"move_accel", &P.move_accel, 60.0f, 5, 1000, PF_NONE, "a / j start/stop acceleration [deg/s^2]"},
    {"move_limit", &P.move_limit, 120.0f, 10, 160, PF_NONE, "a / j targets are clamped here [deg]"},
    {"su_a", &P.su_a, 60.0f, 5, 300, PF_NONE, "swing-up: pumping acceleration [rad/s^2]"},
    {"su_eref", &P.su_eref, 1.5f, -2, 10, PF_NONE, "swing-up: energy target"},
    {"su_le", &P.su_le, 0.172f, 0.05f, 1.0f, PF_NONE, "swing-up: pendulum length for the energy [m]"},
    {"su_ka", &P.su_ka, 30.0f, 0, 300, PF_NONE, "swing-up: pull the arm back to the centre"},
    {"su_kad", &P.su_kad, 8.0f, 0, 100, PF_NONE, "swing-up: arm speed damping"},
    {"su_kick", &P.su_kick, 60.0f, 0, 300, PF_NONE, "swing-up: start kick from rest [rad/s^2]"},
    {"su_catch_deg", &P.su_catch_deg, 20.0f, 5, 60, PF_NONE, "swing-up: catch window [deg]"},
    {"su_egate", &P.su_egate, -2.5f, -19, 5, PF_NONE, "swing-up: pump the whole swing below this energy"},
    {"su_emin", &P.su_emin, -0.6f, -10, 5, PF_NONE, "swing-up: least energy for a catch at the window edge"},
    {"su_emax", &P.su_emax, 1.0f, -5, 20, PF_NONE, "swing-up: most energy for a catch"},
    {"su_retries", &P.su_retries, 5.0f, 0, 50, PF_INT, "swing-up: retries after a missed catch"},
    {"su_arm_win", &P.su_arm_win, 70.0f, 10, 150, PF_NONE, "swing-up: catch only with the arm within this of the swing centre [deg]"},
    {"down_slip", &P.down_slip, 6.0f, 1, 45, PF_NONE, "re-zero the hanging angle if it moved more than this [deg]"},
    {"current_ma", &P.current_ma, 1000.0f, 200, 2000, PF_MOTOR, "motor current [mA]"},
    {"microsteps", &P.microsteps, 16.0f, 1, 256, PF_MOTOR | PF_IDLE | PF_INT, "microsteps (1,2,4,..,256)"},
    {"motor_dir", &P.motor_dir, 1.0f, -1, 1, PF_MOTOR | PF_IDLE | PF_INT, "+1 / -1: motor direction for a positive arm angle"},
    {"spread_dps", &P.spread_dps, 0.0f, 0, 2000, PF_MOTOR, "SpreadCycle above this arm speed [deg/s], 0 = StealthChop always"},
    {"accel_dps2", &P.accel_dps2, 60000.0f, 1000, 200000, PF_MOTOR, "stepper ramp [deg/s^2] (keep high)"},
    {"plan_ms", &P.plan_ms, 8.0f, 4, 40, PF_MOTOR | PF_IDLE | PF_INT, "steps queued ahead [ms] (lower = less delay, keep >= 4)"},
    {"step_mode", &P.step_mode, 1.0f, 0, 1, PF_IDLE | PF_INT, "1 = steps queued per 2 ms slot (default), 0 = library speed ramp (old)"},
    {"zero_band", &P.zero_band, 2.0f, 0, 20, PF_NONE, "arm speeds below this are sent as 0 (hold) [deg/s]"},
    {"hold_ms", &P.hold_ms, 1000.0f, 0, 10000, PF_NONE, "coils stay on this long after a stop [ms]"},
    {"sync_tau", &P.sync_tau, 2.0f, 0.1f, 30, PF_NONE, "arm angle pulled onto the real step count [s]"},
    {"enc_sf", &P.enc_sf, 4.0f, 2, 16, PF_ENC | PF_INT, "AS5600 slow filter 2/4/8/16 (settling 0.29/0.55/1.1/2.2 ms)"},
    {"enc_fth", &P.enc_fth, 0.0f, 0, 7, PF_ENC | PF_INT, "AS5600 fast-filter threshold, 0 = off (quietest)"},
    {"enc_glitch", &P.enc_glitch, 0.6f, 0, 10, PF_NONE, "drop single-sample spikes bigger than this [deg], 0 = off"},
    {"tele_hz", &P.tele_hz, 50.0f, 1, 500, PF_INT, "WiFi (UDP) data rate [Hz]"},
    {"stream_hz", &P.stream_hz, 100.0f, 1, 250, PF_INT, "'r' text stream rate [Hz]"},
};
static const int N = sizeof(TABLE) / sizeof(TABLE[0]);
static const char *NS = "furutap";

int Params::count() { return N; }
const ParamDef &Params::at(int i) { return TABLE[i]; }

const ParamDef *Params::find(const char *name) {
    for (int i = 0; i < N; i++)
        if (strcasecmp(TABLE[i].name, name) == 0) return &TABLE[i];
    return nullptr;
}

void Params::loadDefaults() {
    for (int i = 0; i < N; i++) *TABLE[i].v = TABLE[i].def;
    changedFlags |= PF_MOTOR | PF_PRED | PF_ENC;
}

void Params::begin() {
    loadDefaults();
    Preferences p;
    if (p.begin(NS, true)) {
        for (int i = 0; i < N; i++) {
            if (p.isKey(TABLE[i].name)) {
                float v = p.getFloat(TABLE[i].name, TABLE[i].def);
                if (isfinite(v) && v >= TABLE[i].lo && v <= TABLE[i].hi) *TABLE[i].v = v;
            }
        }
        p.end();
    }
    changedFlags |= PF_MOTOR | PF_PRED;
}

const char *Params::set(const char *name, float value, bool idle) {
    const ParamDef *d = find(name);
    if (!d) return "unknown parameter (type 'params' for the list)";
    if (!isfinite(value)) return "not a number";
    if ((d->flags & PF_IDLE) && !idle) return "only while stopped: send x first";
    if (d->flags & PF_INT) value = roundf(value);
    if (strcmp(d->name, "motor_dir") == 0 && value == 0) return "use +1 or -1";
    if (strcmp(d->name, "enc_sf") == 0) {
        int m = (int)roundf(value);
        if (m != 2 && m != 4 && m != 8 && m != 16) return "enc_sf must be 2, 4, 8 or 16";
    }
    if (strcmp(d->name, "microsteps") == 0) {
        int m = (int)value;
        if (m < 1 || m > 256 || (m & (m - 1))) return "microsteps must be 1, 2, 4, 8, 16, 32, 64, 128 or 256";
    }
    if (value < d->lo || value > d->hi) {
        static char why[64];
        snprintf(why, sizeof why, "out of range (%g .. %g)", d->lo, d->hi);
        return why;
    }
    *d->v = value;
    changedFlags |= d->flags & (PF_MOTOR | PF_PRED | PF_ENC);
    return "";
}

bool Params::save() {
    Preferences p;
    if (!p.begin(NS, false)) return false;
    bool ok = true;
    for (int i = 0; i < N; i++) ok &= p.putFloat(TABLE[i].name, *TABLE[i].v) == sizeof(float);
    p.end();
    return ok;
}
