#pragma once
// Arduino IDE builds can't pass -D flags: a sketch may supply its overrides here.
#if __has_include("sketch_overrides.h")
#include "sketch_overrides.h"
#endif
// =============================================================================
//  Controller ESP32 configuration (the SMC board itself is NOT reflashed)
// =============================================================================

// ---------------- SMC link: CAN (default) or I2C -------------------------------
#define SMC_LINK_I2C    1
#define SMC_LINK_CAN    2
#ifndef SMC_LINK
#define SMC_LINK        SMC_LINK_CAN    // CAN (500 kbit/s) for the balancing demos; I2C works but is slower
#endif

// I2C link: controller Wire1 (master) -> SMC I2C header (slave, SMC GPIO13/14).
// 4.7k pull-ups to 3.3 V on SDA and SCL, common GND, wires < 20 cm.
#define PIN_SMC_SDA     17          // TODO controller pins (WROOM-32: e.g. 21)
#define PIN_SMC_SCL     18          // TODO                  (WROOM-32: e.g. 22)
#define SMC_I2C_ADDR    0x2A        // SMC i2c_addr (factory default 0x2A)
#define SMC_I2C_HZ      400000      // 400 kHz needed for 500 Hz commands + reply polling
#define SMC_I2C_POLL_US 10000       // one 32-byte reply read per 10 ms. Faster polling wedges the
                                    // ESP32-S3 I2C slave (see Project_SMC_I2C_Master: it uses 12 ms)
#define SMC_I2C_WRITE_RETRIES 2     // a write the busy slave NACKs is retried after 300 us
#define SMC_I2C_TIMEOUT_MS 50       // the SMC's I2C slave clock-stretches while its callback runs; a
                                    // short master timeout aborts reads mid-transfer and desyncs the
                                    // stream (CRC errors). 50 ms = Arduino default, as Project_SMC_I2C_Master
#define SMC_I2C_CMD_DIV 5           // I2C: send RUN_VELOCITY every 5th tick (100 Hz). Each command
                                    // makes the SMC queue a 9-byte ACK; 500/s would overflow what
                                    // 10 ms polling drains. Sim: control still fine down to 50 Hz.

// CAN link (needs an SN65HVD230 on the controller): set SMC_LINK SMC_LINK_CAN
#ifndef PIN_CAN_TX
#define PIN_CAN_TX      10          // controller -> SN65HVD230 TXD (S3 default; WROOM-32: e.g. 5)
#define PIN_CAN_RX      11          // controller <- SN65HVD230 RXD (S3 default; WROOM-32: e.g. 4)
#endif
#define SMC_NODE_ID     0x0A        // your SMC's CAN node id

// ---------------- Sensor I2C bus (controller Wire) -----------------------------
// Pendulum AS5600 and/or BNO085. Separate bus from the SMC link.
#define PIN_SDA         8
#define PIN_SCL         9
#define I2C_FREQ_HZ     400000      // use 100000 if the pendulum cable is long/noisy
#define PIN_BNO_RST     -1          // optional GPIO to BNO085 RST

// ---------------- SMC runtime settings ----------------
// Pushed at startup, RAM only: rebooting the SMC restores your normal configuration.
#define SMC_MICROSTEPS      16
#define SMC_CURRENT_mA      1200    // baseline current while balancing
#ifndef SMC_ACCEL_DEG_S2
#define SMC_ACCEL_DEG_S2    60000.0f// SMC ramp set very high: the controller does the shaping
#endif
#define SMC_SPREAD_DEG_S    0.0f    // always SpreadCycle: switching modes at 5 deg/s jerked the arm
                                    // while balancing (live: 'sp <deg/s>')
#ifndef SMC_TELEMETRY_HZ
#if SMC_LINK == SMC_LINK_CAN
#define SMC_TELEMETRY_HZ    50      // CAN: fastest telemetry, as in the bench runs
#else
#define SMC_TELEMETRY_HZ    25      // keeps the SMC's I2C reply ring from filling (it sees fresh data at 50 Hz max)
#endif
#endif
#define SMC_MIN_CMD_DEG_S   1.0f    // never send exactly 0: the SMC treats 0 as stop and
                                    // auto-disables the coils (would drop holding torque)
#define SMC_CMD_TIMEOUT_MS  100     // SMC fw >= 1.4: SMC stops by itself if commands stop for this long
#define SMC_ZERO_BAND_DEG_S 2.0f    // SMC fw >= 1.4: |cmd| below this is sent as 0 (hold torque, no slow-step lag)
#define SMC_LINK_TIMEOUT_MS 200     // no ACK/telemetry for this long while active -> stop
#define SMC_FOLLOW_ERR_LIMIT_DEG 6.0f // step-loss limit (SMC encoder vs steps)

// ---------------- Telemetry to PC ----------------
#define TELEMETRY_HZ    100

// =============================================================================
//  FURUTA (rotary inverted pendulum)
// =============================================================================
#define FUR_ARM_R        0.1455f    // motor axis -> pendulum beam centre [m] (printed arm)
#define FUR_LE           0.19f      // equivalent pendulum length J/(m*l) [m]; printed beam + 3x M4 tip weights
#define FUR_DT_MS        2          // 500 Hz (SMC comms task polls every 2 ms)
#define FUR_U_MAX        300.0f     // arm accel limit [rad/s^2]
#define FUR_W_MAX        35.0f      // arm speed limit [rad/s]
#define FUR_K            {-12.6241f, -10.2074f, -303.0935f, -42.2051f}    // sim/design_and_sim.py (softer: survives 60 ms delay)
#define FUR_PEND_DIR     (+1)       // set by the 't' sign test
#define FUR_CATCH_DEG    12.0f
#define FUR_FALL_DEG     45.0f
#define FUR_ARM_LIMIT_DEG 150.0f    // cable safety
#define FUR_THD_LPF_HZ   30.0f      // pendulum-rate filter (live: 'f <Hz>'); 60 Hz let the AS5600's
                                    // 0.09 deg steps through as 15-25 Hz motor chatter
#define FUR_NOTCH_HZ     21.0f      // balance command notch at the firm arm's vibration (live: 'n <Hz> [Q]', 0 = off)
#define FUR_NOTCH_Q       1.5f      // width: lower = wider (1.5 covers ~15-28 Hz)
#define FUR_TRIM_TAU_S   4.0f       // upright-offset learning time constant while balancing
#define FUR_DELAY_MS     35.0f      // command->motion delay to compensate (live: 'd <ms>').
                                    // Bench (SMC fw 1.4, CAN): true delay ~16-25 ms typical, <=34 ms worst.
                                    // Sim: 30 ms balances for true delays ~8..38 ms (36 ms would fail below ~20).
// swing-up (fitted on the real swing records: Le 0.172 m, damping ~0.5 /s, ~20 ms lag):
// u = A * sat(3*(E - EREF)) * tanh(thd*cos/0.5) * gate - KA*alpha - KAD*w
// gate = pump only in the lower half of the swing, so the pendulum arrives at the top slowly.
// Live tuning: 'su <A> [EREF] [KA] [KAD]'.
#define FUR_SU_A         60.0f      // pumping arm acceleration [rad/s^2]
#define FUR_SU_EREF      1.5f       // energy target (2.5 suited the loose arm; firm arm: 1.5 best in tests, 1.0 hovered short)
#define FUR_SU_LE        0.172f     // pendulum length used for the energy (measured from the swings)
#define FUR_SU_KA        30.0f      // pull the arm back to the centre
#define FUR_SU_KAD       8.0f
#define FUR_SU_CATCH_DEG 30.0f
#define FUR_SU_EGATE     -2.5f      // pump the whole swing below this energy, lower half only above (~45 deg from top)
#define FUR_SU_CATCH_EMIN -0.6f    // catch at 30 deg only with this much energy (else swing once more; <12 deg always)
#define FUR_SU_CATCH_EMAX  1.5f    // ... and not with more than this: such a fast arrival flies over and throws the arm
#define FUR_SU_RETRIES   5          // missed catch -> swing up again (this many times)
#define FUR_DOWN_SLIP_DEG 6.0f      // b/u start: re-zero if the still-hanging angle moved more than this
                                    // (pivot friction lets it rest up to ~3 deg off true bottom: not a slip)
#define FUR_ARM_HOLD_KI  0.015f     // balance: slowly brings the arm back to 0 deg (~3 s)
// arm angle commands while balancing ('a <deg>', 'j <deg>')
#define FUR_MOVE_SPEED_DEG_S      45.0f   // default move speed
#define FUR_MOVE_SPEED_MAX_DEG_S  90.0f   // fastest allowed ('a <deg> <deg/s>')
#define FUR_MOVE_ACCEL_DEG_S2     60.0f   // gentle start/stop: the pendulum only tilts ~2-3 deg
#define FUR_MOVE_LIMIT_DEG       120.0f   // targets clamped here (cable limit is 150)
#define FUR_SMC_SYNC_TAU_S 2.0f     // arm angle slowly pulled onto the SMC step count
#define ADDR_AS5600      0x36

// =============================================================================
//  DRUM (single-wheel pitch balancer)
// =============================================================================
#define DRUM_R           0.0505f    // Ø99 printed drum + ~1 mm grip wrap (rubber bands / tape)
#define DRUM_U_MAX       6.0f
#define DRUM_V_MAX       1.5f
#define DRUM_K           {-8.2793f, -13.8339f, -102.8838f, -13.8992f}
#define DRUM_IMU_AXIS    1          // 0 = tilt about IMU X, 1 = about IMU Y
#define DRUM_IMU_DIR     (+1)       // + must mean leaning toward +x (forward)
#define DRUM_TRIM_DEG    0.0f
#define DRUM_START_DEG   3.0f
#define DRUM_FALL_DEG    35.0f
#define DRUM_XREF_RATE   0.15f
#define DRUM_DT_NOM_S    0.0025f    // IMU rate (400 Hz) used by the predictor
#define DRUM_LE          0.194f     // equivalent body length J/(m*l) [m] (sim/design_and_sim.py)
#define DRUM_DELAY_MS    35.0f      // command->motion delay to compensate (live: 'd <ms>').
                                    // Includes a few ms for BNO085 fusion latency; sim: 8..48 ms true delay OK
#define ADDR_BNO085      0x4A
