/*
 * Config.h — pin map, hardware constants, and factory-default configuration.
 *
 * The SmcConfig struct (defined in smc_protocol.h) is BOTH the wire config and
 * the firmware's runtime config. Everything here is the compile-time default;
 * ConfigStore loads saved values from NVS at boot and the host can override at
 * runtime. Change hardware pins ONLY in the single block below.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include "smc_protocol.h"

// ============================================================================
//  PIN MAP (ESP32-S3)  —  the ONE place to edit hardware pin assignments.
//  Verified on the bring-up board: EN=4, DIR=15 (the socket silkscreen table
//  swap is intentional; see docs/PINMAP.md).
// ============================================================================
// Driver socket — common step/dir/enable
#define PIN_EN            4    // Enable (active LOW)
#define PIN_DIR           15   // Direction
#define PIN_STEP          16   // Step

// Driver socket — Config lines (function depends on driver type; each Driver*::begin owns its pins)
#define PIN_CFG1_A        18   // A4988: RST  | TMC2209: UART RX (direct)  | TMC5160: SPI MISO (SDO)
#define PIN_CFG1_B        17   // A4988: Hi-Z | TMC2209: UART TX (resistor)| TMC5160: Hi-Z
#define PIN_CFG2          6    // A4988: MS2  | TMC2209: AD1 (addr)        | TMC5160: SPI SCK
#define PIN_CFG3          5    // A4988: MS1  | TMC2209: AD0 (addr)        | TMC5160: SPI MOSI (SDI)
#define PIN_CFG4          7    // A4988: MS3  | TMC2209: SPREAD            | TMC5160: SPI CS

// AS5600 magnetic encoder (I2C master, controller 0 / Wire)
#define PIN_I2C_SDA       8
#define PIN_I2C_SCL       9

// Host I2C-slave bus (controller 1 / Wire1) for an SBC master (Raspberry Pi /
// Jetson). Independent of the AS5600 master bus above. Add 4.7k pull-ups to 3.3V
// on both lines (the SBC side usually has them). Address is 7-bit.
#define PIN_I2C_SLAVE_SDA 13
#define PIN_I2C_SLAVE_SCL 14
#define I2C_SLAVE_ADDR    0x2A

// CAN transceiver (SN65HVD230)
#define PIN_CAN_TX        10
#define PIN_CAN_RX        11

// INA240A3 current-sense analog output -> ESP32-S3 ADC.
// TODO(HW-VERIFY): confirm which ADC-capable GPIO the INA240 OUT lands on.
#define PIN_INA240_ADC    1

// Driver DIAG / stall outputs -> ESP32-S3 inputs. RESERVED for a future hardware
// stall / auto-home path; NO firmware uses these yet — homing is encoder-based
// (see MotorController::runHoming). They exist so the PCB is routed and ready if a
// DIAG-based trip is added later. Both are free, interrupt-capable, non-strapping
// GPIOs (unconnected on U1 in hardware/kicad). Route to the driver socket:
//   TMC2209:  DIAG  (StallGuard/OTP)      + INDEX (microstep index)
//   TMC5160:  DIAG0 (configurable status) + DIAG1 (configurable status)
//   A4988:    no such outputs — leave unconnected.
// The exact socket header position for each signal differs per StepStick vendor;
// verify against your module's pinout before wiring (same caveat as the CFG lines).
#define PIN_DIAG_A        12   // socket DIAG  (TMC2209 DIAG  / TMC5160 DIAG0)
#define PIN_DIAG_B        47   // socket INDEX (TMC2209 INDEX / TMC5160 DIAG1)

// Status LED (D_STAT1) -> firmware-driven health indicator. Active-high:
//   GPIO2 -> R_STAT -> LED -> GND. GPIO2 is a normal non-strapping pin on the
// ESP32-S3 (strapping pins are 0/3/45/46), safe to drive from boot. Independent
// of the hardwired power LED (D_PWR1). Blink scheme lives in StatusLed.h.
#define PIN_LED_STATUS    2

// ============================================================================
//  HARDWARE CONSTANTS
// ============================================================================
#define TMC_RSENSE        0.11f   // TMC2209 breakout on-board sense resistor (ohms)
#define TMC_UART_ADDR     0b00    // MS1/MS2 both LOW -> UART address 0
#define TMC_FCLK          12000000.0f  // TMC internal clock (Hz) for TPWMTHRS (2209/5160)
// TODO(HW-VERIFY): match your TMC5160 breakout's sense resistor (commonly 0.075).
#define TMC5160_RSENSE    0.075f

// Driver status polling. The control loop calls DriverBase::poll() every iteration;
// UART/SPI drivers refresh their cached diagnostics with AT MOST ONE short
// transaction per step, spread out so the encoder wrap-tracker (Encoder::update) is
// never starved. A blocking status burst here was capping the usable closed-loop
// speed on the TMC2209 (missed AS5600 wraps -> false velocity fault); see
// docs/TUNING.md. This is the minimum ms between poll steps; a full status refresh
// takes (#steps * this) ms, which is plenty for diagnostics.
#define TMC_POLL_STEP_MS  5

// TMC open-load (OLA/OLB) detection is only valid at low velocity. Above this OUTPUT
// speed the phase current legitimately can't reach setpoint within a chopper period
// at high back-EMF, which reads identically to an open coil, so the flag false-trips.
// Suppress the (meaningless) open-load flag in telemetry above this commanded speed.
#define OPEN_LOAD_VALID_MAX_DEG_S  120.0f

// INA240A3 = 100 V/V gain (board is stuffed with the A3 variant); external
// shunt = 10 mOhm (R010).
// Vout = I_load * R_shunt * gain  ->  0.010 * 100 = 1 V/A = 1 mV/mA.
// Full scale ~= 3.1 V / 1 mV/mA ~= 3.0-3.1 A (bench PSU dependent).
// Power the INA240 from 3.3 V and tie REF1/REF2 to GND (unidirectional).
#define INA240_GAIN       100.0f
#define INA240_SHUNT_OHM  0.010f
#define INA240_VREF_MV    0.0f    // unidirectional (0A -> ~0V); refined by calibration
#define ADC_VREF_MV       3300.0f // ADC full-scale after 11dB attenuation (approx)

// TWAI / CAN
#define CAN_NODE_ID_DEFAULT   0x0A
#define CAN_BITRATE_500K      1

// Motion responsiveness (fw 1.4)
// FastAccelStepper plans this far ahead. The library default (20 ms) meant every
// speed change, including RUN_VELOCITY streams and closed-loop corrections, took
// effect only after ~20 ms of already-queued steps. Its refill task runs every
// ~4 ms and the library recommends >= 2 cycles (8 ms); too small and a running
// motor can stop suddenly. 10 ms halves the latency with margin for WiFi load.
// Set once at boot (the library only allows changing it while stopped).
#define STEP_PLANNING_MS      10
// Keep the coils energised this long after motion ends, then auto-disable as
// before (was: off immediately). Holds position between moves and through zero-
// speed crossings when velocity commands are streamed.
#define HOLD_AFTER_STOP_MS    1000
// Comms task poll period (was 2 ms): halves worst-case command pickup latency.
#define COMMS_POLL_MS         1

// Telemetry
#define TELEMETRY_MIN_HZ      1
#define TELEMETRY_MAX_HZ      100
#define TELEMETRY_DEFAULT_HZ  2

// ============================================================================
//  FACTORY DEFAULT CONFIG  (ported from the original firmware #defines)
// ============================================================================
static inline SmcConfig smcDefaultConfig() {
    SmcConfig c;
    c.gear_ratio            = 3.705f;   // planetary reduction
    c.motor_steps_per_rev   = 200.0f;   // 1.8deg stepper
    c.microsteps            = 16;
    c.baseline_velocity_deg = 360.0f;   // deg/s of the OUTPUT shaft
    c.accel_deg_s2          = 90.0f;
    c.baseline_current_ma   = 600;
    c.max_current_ma        = 1200;
    c.target_tolerance_deg  = 0.2f;
    c.mid_move_slip_deg     = 5.0f;
    c.velocity_slip_tol     = 15.0f;
    c.loop_mode             = SMC_LOOP_CLOSED;
    c.driver_type           = SMC_DRV_TMC2209;
    c.can_node_id           = CAN_NODE_ID_DEFAULT;
    c.spread_threshold_deg_s = 0.0f;    // 0 = StealthChop only (opt-in hybrid)
    c.invert_dir            = 0;        // user axis-direction override (flips motor+encoder)
    c.encoder_invert        = 0;        // motor<->encoder wiring alignment (auto-set by ALIGN_ENCODER)
    c.encoder_at_output     = 0;        // 0 = encoder on motor shaft (legacy); 1 = on output shaft
    c.i2c_addr              = I2C_SLAVE_ADDR;  // 7-bit host-bus slave address (runtime-settable)
    return c;
}

// Adaptive-control tuning that is not (yet) host-exposed — kept as constants.
#define VELOCITY_DOWNSHIFT   0.8f    // drop speed 20% on stall
#define CURRENT_BOOST_MA     100     // add 100 mA on stall
#define MAX_STALL_TIME_MS    2000    // position-mode fatal timeout
#define VEL_ABORT_TIME_MS    5000    // velocity-mode fatal timeout
#define VEL_RECOVERY_COOLDOWN_MS 500
#define VEL_CRUISE_COOLDOWN_MS   2000
#define MIN_VELOCITY_DEG     10.0f

// Sensorless homing (encoder vs commanded steps; driver-agnostic). Used when a HOME
// command leaves a field 0. Thresholds are sized in FULL STEPS at the output
// (360 / (motor_steps_per_rev * gear_ratio)), so they hold for any gear ratio,
// microstep setting and direction. A motor pinned on a stop slips back once it
// lags its field by 2 full steps, so the main (fine) trip must fire well before that.
#define HOME_DEFAULT_VEL_DEG       30.0f   // output deg/s if the command omits it
#define HOME_FINE_FULL_STEPS       0.5f    // fine trip: following error above its cruise value (+ 2 deadbands)
#define HOME_ARM_SETTLE_MS         50      // fine trip arms this long after the commanded ramp ends
#define HOME_HOLD_MIN_US           1000    // the shaft must stay pinned at least this long
#define HOME_TRIP_FULL_STEPS       6.0f    // backstop: commanded travel since the shaft last got further
#define HOME_TRIP_MIN_FULL_STEPS   3.0f    // floor of the backstop (a free motor lags < 2 full steps)
#define HOME_PEAK_DEADBAND_DEG     0.3f    // encoder noise the position tests ignore (deg at the encoder)
#define HOME_DEFAULT_MAXTRAVEL_DEG 720.0f  // safety: give up after this much travel
// Time cap on a seek. Derived from the travel budget (max_travel / seek-speed)
// so a slow seek over a long travel isn't killed before it can reach the stop;
// a fixed cap silently aborts slow homes. Bounded by a floor and a ceiling.
#define HOME_TIMEOUT_MARGIN_MS     2000    // slack added to the computed travel time
#define HOME_TIMEOUT_MIN_MS        4000    // never give up sooner than this
#define HOME_TIMEOUT_MAX_MS        60000   // absolute safety ceiling
#define HOME_POLL_US               200     // encoder-poll pacing in the fast seek loop
#define HOME_YIELD_MS              8       // feed the scheduler/WDT + republish this often
#define HOME_SETTLE_MS             30      // let the rotor come to rest before reading where it stopped

// Derived helpers
static inline float stepsPerOutputRev(const SmcConfig &c) {
    return c.motor_steps_per_rev * (float)c.microsteps * c.gear_ratio;
}
static inline float stepsPerDegree(const SmcConfig &c) {
    return stepsPerOutputRev(c) / 360.0f;
}

#endif // CONFIG_H
