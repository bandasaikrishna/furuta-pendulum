/*
 * Params.h - every tunable value of the Furuta firmware, by name.
 *
 *   set <name> <value>   change it live (over USB or WiFi)
 *   get <name>           show one value
 *   params [prefix]      list all (or e.g. "params su" for the swing-up ones)
 *   save                 store all current values in flash (NVS "furutap")
 *   defaults             back to the built-in defaults (then 'save' to keep them)
 *
 * Values are stored one by one under their own name, so a later firmware that adds
 * parameters keeps the saved ones and uses defaults for the new ones.
 */
#ifndef FURUTA_PARAMS_H
#define FURUTA_PARAMS_H

#include <Arduino.h>

struct FurutaParams {
    // ---- balance (LQR) ----
    float k[4];          // u = -(k0*(alpha-ref) + k1*(w-wref) + k2*theta + k3*theta_dot)
    float kc[4];         // stiffer gains for the first second after a swing-up catch
    float delay_ms;      // command -> motion delay the predictor compensates
    float thd_lpf_hz;    // pendulum-rate low-pass filter
    float notch_hz;      // notch on the balance command at the arm's vibration (0 = off)
    float notch_q;
    float u_max;         // arm acceleration limit [rad/s^2]
    float w_max;         // arm speed limit [rad/s]
    float catch_deg;     // 'b': take over within this angle of upright
    float fall_deg;      // stop when the pendulum falls past this
    float arm_limit;     // cable safety [deg]
    float trim_tau;      // upright-offset learning time constant [s]
    float arm_hold_ki;   // brings the arm back to its reference slowly
    // ---- model used by the delay predictor ----
    float pend_le;       // equivalent pendulum length [m]
    float arm_r;         // motor axis -> pendulum beam centre [m]
    float arm_eff;       // measured arm strength ('lag'): 1 = as the model, 0.6 = 60 %
    // ---- arm moves while balancing (a / j) ----
    float move_speed;    // default [deg/s]
    float move_speed_max;
    float move_accel;    // [deg/s^2]
    float move_limit;    // targets clamped here [deg]
    // ---- swing-up ----
    float su_a;          // pumping acceleration [rad/s^2]
    float su_eref;       // energy target
    float su_le;         // pendulum length for the energy [m]
    float su_ka;         // pull the arm back to the swing centre
    float su_kad;
    float su_kick;       // start kick from rest [rad/s^2]
    float su_catch_deg;
    float su_egate;
    float su_emin;
    float su_emax;
    float su_retries;
    float su_arm_win;    // catch only while the arm is this close to the swing centre [deg]
    float down_slip;     // re-zero the hanging angle if it moved more than this [deg]
    // ---- motor / driver ----
    float current_ma;
    float microsteps;
    float motor_dir;     // +1 / -1: which way is a positive arm angle
    float spread_dps;    // StealthChop -> SpreadCycle above this arm speed (0 = StealthChop always)
    float accel_dps2;    // stepper ramp, set very high: the controller does the shaping
    float plan_ms;       // stepper look-ahead (lower = less delay)
    float step_mode;     // 1 = steps streamed per 2 ms slot (timed moves), 0 = library speed ramp
    float zero_band;     // |speed| below this [deg/s] is sent as 0 (hold)
    float hold_ms;       // keep the coils on this long after a stop, then release
    float sync_tau;      // arm angle slowly pulled onto the real step count [s]
    // ---- pendulum sensor (AS5600) ----
    float enc_sf;        // chip slow filter: 2, 4, 8 or 16 (more = quieter, slower)
    float enc_fth;       // chip fast-filter threshold 0..7 (0 = off: slow filter only)
    float enc_glitch;    // firmware spike filter [deg], 0 = off
    // ---- telemetry ----
    float tele_hz;       // WiFi (UDP) data rate
    float stream_hz;     // 'r' text stream rate (USB / WiFi console)
};

extern FurutaParams P;

enum : uint8_t {
    PF_NONE  = 0,
    PF_IDLE  = 1,   // only changed while stopped
    PF_MOTOR = 2,   // re-apply the motor / driver settings
    PF_PRED  = 4,   // re-initialise the delay predictor
    PF_INT   = 8,   // whole number
    PF_ENC   = 16,  // re-configure the AS5600
};

struct ParamDef {
    const char *name;
    float      *v;
    float       def, lo, hi;
    uint8_t     flags;
    const char *help;
};

namespace Params {
    void begin();                                   // defaults, then load from flash
    const ParamDef *find(const char *name);
    int  count();
    const ParamDef &at(int i);
    // Returns "" on success, else the reason it was refused.
    const char *set(const char *name, float value, bool idle);
    bool save();
    void loadDefaults();
    extern volatile uint8_t changedFlags;           // PF_MOTOR / PF_PRED raised by set()
}

#endif
