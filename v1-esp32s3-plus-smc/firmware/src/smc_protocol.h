/*
 * smc_protocol.h — Stepper Motor Controller host wire protocol
 * SINGLE SOURCE OF TRUTH. Shared by:
 *   - firmware (firmware/Project_SMC, included as ../../protocol/smc_protocol.h)
 *   - host tools / GUI (mirrored in smc_protocol.py — keep the two in sync)
 *
 * Transport-agnostic binary protocol. Over a byte stream (USB CDC) a framing
 * layer is used; over CAN the same message IDs and little-endian payloads are
 * carried in the 8-byte data field (see docs/PROTOCOL.md).
 *
 * Serial frame layout (all multi-byte payload fields are little-endian):
 *
 *   +------+-----+----------+--------+-----+--------------+-----------+
 *   | 0xAA | VER | MSG_TYPE | MSG_ID | LEN | PAYLOAD[LEN] |  CRC16    |
 *   +------+-----+----------+--------+-----+--------------+-----------+
 *     start                                                  hi, lo
 *
 *   CRC16 (CCITT-FALSE, poly 0x1021, init 0xFFFF) is computed over
 *   VER, MSG_TYPE, MSG_ID, LEN and PAYLOAD (the start byte is excluded),
 *   and transmitted high byte first.
 */
#ifndef SMC_PROTOCOL_H
#define SMC_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Framing constants ---- */
#define SMC_START_BYTE     0xAA
#define SMC_PROTOCOL_VER   0x06
#define SMC_MAX_PAYLOAD    64
#define SMC_HEADER_LEN     5     /* start,ver,type,id,len */
#define SMC_CRC_LEN        2
#define SMC_MAX_FRAME      (SMC_HEADER_LEN + SMC_MAX_PAYLOAD + SMC_CRC_LEN)

/* ---- Message types (frame MSG_TYPE field) ---- */
enum SmcMsgType {
    SMC_MT_CMD       = 0x01,  /* host -> board: a command (MSG_ID = SmcCmdId)   */
    SMC_MT_ACK       = 0x02,  /* board -> host: command accepted                */
    SMC_MT_NACK      = 0x03,  /* board -> host: command rejected (error code)   */
    SMC_MT_TELEMETRY = 0x04,  /* board -> host: SmcTelemetry snapshot           */
    SMC_MT_CONFIG    = 0x05,  /* board -> host: SmcConfig (reply to GET_CONFIG) */
    SMC_MT_WIFI_STATUS = 0x06,/* board -> host: SmcWifiStatus (reply to GET_WIFI) */
    SMC_MT_FIELDS    = 0x07,  /* board -> host: selective fields (reply to GET_FIELDS):
                                 u16 mask (echoed) + requested fields packed in
                                 ascending bit order, each little-endian.        */
    SMC_MT_VERSION   = 0x08   /* board -> host: SmcVersion (reply to GET_VERSION) */
};

/* ---- Command IDs (frame MSG_ID field when MSG_TYPE == CMD) ---- */
enum SmcCmdId {
    SMC_CMD_MOVE_ABS         = 0x01,  /* f32 deg (absolute output-shaft angle)  */
    SMC_CMD_MOVE_REL         = 0x02,  /* f32 deg (relative)                     */
    SMC_CMD_RUN_VELOCITY     = 0x03,  /* f32 deg/s (signed; 0 = stop)           */
    SMC_CMD_STOP             = 0x04,  /* (no payload) stop + restore baselines  */
    SMC_CMD_SET_VELOCITY     = 0x05,  /* f32 deg/s (baseline)                   */
    SMC_CMD_SET_ACCEL        = 0x06,  /* f32 deg/s^2                            */
    SMC_CMD_SET_CURRENT      = 0x07,  /* u16 mA (baseline)                      */
    SMC_CMD_SET_MICROSTEPS   = 0x08,  /* u16                                    */
    SMC_CMD_SET_LOOP_MODE    = 0x09,  /* u8 (0 open, 1 closed)                  */
    SMC_CMD_SET_ZERO         = 0x0A,  /* (no payload) zero the encoder here     */
    SMC_CMD_SET_KINEMATICS   = 0x0B,  /* SmcKinematics                          */
    SMC_CMD_SET_DRIVER_TYPE  = 0x0C,  /* u8 (SmcDriverType)                     */
    SMC_CMD_ENABLE_TELEMETRY = 0x0D,  /* SmcTelemetryCfg                        */
    SMC_CMD_CONFIG_SAVE      = 0x0E,  /* (no payload) persist config to NVS     */
    SMC_CMD_CONFIG_RESET     = 0x0F,  /* (no payload) restore factory defaults  */
    SMC_CMD_GET_CONFIG       = 0x10,  /* (no payload) -> MSG_TYPE_CONFIG reply  */
    SMC_CMD_GET_STATUS       = 0x11,  /* (no payload) -> MSG_TYPE_TELEMETRY     */
    SMC_CMD_SET_CONFIG_ALL   = 0x12,  /* SmcConfig (push full config at once)   */
    SMC_CMD_GET_FIELDS       = 0x13,  /* u16 field mask -> MSG_TYPE_FIELDS reply */
    SMC_CMD_REBOOT           = 0x14,  /* (no payload) restart the MCU           */
    /* ---- Per-field config setters (added on top of v6; additive, no bump). ----
     * Each mutates one SmcConfig field live; persist with CONFIG_SAVE.          */
    SMC_CMD_SET_MAX_CURRENT     = 0x1B,  /* u16 mA  (retune ceiling)             */
    SMC_CMD_SET_TARGET_TOL      = 0x1C,  /* f32 deg (position tolerance)         */
    SMC_CMD_SET_MID_SLIP        = 0x1D,  /* f32 deg (mid-move slip threshold)    */
    SMC_CMD_SET_VEL_SLIP        = 0x1E,  /* f32 deg/s (velocity slip tolerance)  */
    SMC_CMD_SET_CAN_NODE_ID     = 0x1F,  /* u8  (takes effect after save+reboot) */
    SMC_CMD_SET_SPREAD_THRESH   = 0x20,  /* f32 deg/s (StealthChop->SpreadCycle) */
    SMC_CMD_SET_INVERT_DIR      = 0x21,  /* u8  (0/1 motor+encoder direction)    */
    /* ---- WiFi (added on top of v6; framing unchanged, so no version bump) ---- */
    SMC_CMD_WIFI_SET_SSID    = 0x15,  /* ASCII SSID     (<=32 bytes, not NUL-term) */
    SMC_CMD_WIFI_SET_PASS    = 0x16,  /* ASCII password (<=63 bytes)               */
    SMC_CMD_WIFI_SET_TOKEN   = 0x17,  /* ASCII auth token (<=32 bytes; "" = open)  */
    SMC_CMD_WIFI_APPLY       = 0x18,  /* SmcWifiApply -> persist + (re)connect STA */
    SMC_CMD_GET_WIFI         = 0x19,  /* (no payload) -> MSG_TYPE_WIFI_STATUS      */
    SMC_CMD_AUTH             = 0x1A,  /* ASCII token; authenticate a WiFi client   */
    /* ---- Sensorless homing (commanded steps vs encoder; works on all drivers) ---- */
    SMC_CMD_HOME             = 0x22,  /* SmcHomeParams -> seek a hard stop, then zero */
    /* ---- Encoder alignment (additive on top of v6; framing unchanged) ---- */
    SMC_CMD_ALIGN_ENCODER      = 0x23, /* (no payload) open-loop nudge, auto-set encoder_invert */
    SMC_CMD_SET_ENCODER_INVERT = 0x24, /* u8 (0/1) flip encoder sign only (manual alignment)     */
    SMC_CMD_SET_ENCODER_AT_OUTPUT = 0x25, /* u8 (0/1) encoder is on the OUTPUT shaft, not the motor */
    SMC_CMD_SET_I2C_ADDR       = 0x26, /* u8 7-bit I2C slave addr (0x08..0x77); re-inits the   */
                                       /* Wire1 slave live + persists on save. For running       */
                                       /* multiple SMCs on one SBC bus, each with a unique addr.  */
    /* ---- Identity (additive on top of v6; framing unchanged) ---- */
    SMC_CMD_GET_VERSION        = 0x27, /* (no payload) -> MSG_TYPE_VERSION. Firmware older than */
                                       /* 1.2.0 NACKs it with ERR_UNKNOWN_CMD.                   */
    /* ---- Streaming safety (additive on top of v6; framing unchanged) ---- */
    SMC_CMD_SET_CMD_TIMEOUT    = 0x28  /* u16 ms: stop a velocity run if no RUN_VELOCITY      */
                                       /* arrives for this long (fault CMD_TIMEOUT). 0 = off.  */
                                       /* RAM only. Firmware older than 1.4.0 NACKs it.        */
};

/* ---- Enums shared in payloads ---- */
enum SmcLoopMode   { SMC_LOOP_OPEN = 0, SMC_LOOP_CLOSED = 1 };

enum SmcMotionState {
    SMC_STATE_IDLE        = 0,
    SMC_STATE_POSITIONING = 1,
    SMC_STATE_VELOCITY    = 2,
    SMC_STATE_FAULT       = 3,
    SMC_STATE_HOMING      = 4   /* running a HOME seek                            */
};

enum SmcDriverType {
    SMC_DRV_TMC2209 = 0,
    SMC_DRV_TMC5160 = 1,  /* reserved (multi-driver phase) */
    SMC_DRV_A4988   = 2   /* reserved (multi-driver phase) */
};

/* Bit flags for SmcTelemetry.driver_flags */
enum SmcDriverFlags {
    SMC_DF_STALL       = 0x01,  /* StallGuard / DIAG asserted                 */
    SMC_DF_OPEN_LOAD   = 0x02,
    SMC_DF_OVERTEMP    = 0x04,
    SMC_DF_UART_FAIL   = 0x08,  /* driver did not answer over UART            */
    SMC_DF_ENCODER_OK  = 0x10,  /* AS5600 answers on I2C                      */
    SMC_DF_ENC_MAGNET  = 0x20   /* ...and a magnet is in range (STATUS MD).
                                 * ENCODER_OK alone does NOT mean the feedback is
                                 * real: a magnetless AS5600 still ACKs and still
                                 * returns an angle. Closed loop requires BOTH.  */
};

/*
 * GET_FIELDS bitmask (SMC_CMD_GET_FIELDS payload, u16, little-endian).
 * Each bit selects one telemetry field. The MT_FIELDS reply packs the requested
 * fields in ASCENDING BIT ORDER (same order as the SmcTelemetry struct), each
 * little-endian, prefixed by the echoed u16 mask. Types per field:
 *   POSITION/VELOCITY/TARGET = f32; TIMESTAMP = u32;
 *   *_CURRENT/MICROSTEPS = u16; LOOP_MODE/MOTION_STATE/DRIVER_FLAGS/
 *   FAULT_CODE/DRIVER_TYPE = u8.
 */
enum SmcField {
    SMC_FIELD_POSITION       = 0x0001,  /* f32 position_deg          */
    SMC_FIELD_VELOCITY       = 0x0002,  /* f32 velocity_deg_s        */
    SMC_FIELD_TARGET         = 0x0004,  /* f32 target_deg            */
    SMC_FIELD_CMD_CURRENT    = 0x0008,  /* u16 commanded_current_ma  */
    SMC_FIELD_MEAS_CURRENT   = 0x0010,  /* u16 measured_current_ma   */
    SMC_FIELD_LOOP_MODE      = 0x0020,  /* u8  loop_mode             */
    SMC_FIELD_MOTION_STATE   = 0x0040,  /* u8  motion_state          */
    SMC_FIELD_DRIVER_FLAGS   = 0x0080,  /* u8  driver_flags          */
    SMC_FIELD_FAULT_CODE     = 0x0100,  /* u8  fault_code            */
    SMC_FIELD_TIMESTAMP      = 0x0200,  /* u32 timestamp_ms          */
    SMC_FIELD_MICROSTEPS     = 0x0400,  /* u16 driver_microsteps     */
    SMC_FIELD_DRIVER_TYPE    = 0x0800,  /* u8  active_driver_type    */
    SMC_FIELD_DRIVER_CURRENT = 0x1000   /* u16 driver_current_ma     */
};

/* Fault codes (SmcTelemetry.fault_code) and NACK error codes */
enum SmcResult {
    SMC_OK              = 0,
    SMC_ERR_BAD_CRC     = 1,
    SMC_ERR_UNKNOWN_CMD = 2,
    SMC_ERR_BAD_LENGTH  = 3,
    SMC_ERR_OUT_OF_RANGE= 4,
    SMC_ERR_NOT_CLOSED  = 5,  /* command needs closed-loop but encoder absent */
    SMC_ERR_BUSY        = 6,
    SMC_FAULT_STALL_ABORT   = 7,  /* motion aborted: jammed at max current    */
    SMC_FAULT_VEL_ABORT     = 8,
    SMC_ERR_UNAUTH          = 9,  /* WiFi client must AUTH before commands    */
    SMC_FAULT_HOME_ABORT    = 10, /* homing found no stop within max travel   */
    SMC_FAULT_CMD_TIMEOUT   = 11  /* velocity run stopped: master went silent  */
};

/* WiFi association state (SmcWifiStatus.state) */
enum SmcWifiState {
    SMC_WIFI_DISABLED   = 0,
    SMC_WIFI_CONNECTING = 1,
    SMC_WIFI_CONNECTED  = 2,
    SMC_WIFI_FAILED     = 3
};

#pragma pack(push, 1)

/* SET_KINEMATICS payload */
typedef struct {
    float    gear_ratio;
    float    motor_steps_per_rev;
    uint16_t microsteps;
} SmcKinematics;

/* ENABLE_TELEMETRY payload */
typedef struct {
    uint8_t  enable;    /* 0/1 */
    uint16_t rate_hz;   /* stream rate; clamped by firmware */
} SmcTelemetryCfg;

/* HOME payload — sensorless homing by commanded steps vs encoder (all drivers).
 * The board drives toward a hard stop until the following error (commanded -
 * encoder travel) rises stall_threshold_deg above its cruise value with the shaft
 * pinned, then zeros the encoder at the contact point and optionally retracts.
 * 0 in any field selects the firmware default (stall_threshold: 0.5 full step at
 * the output + 2 encoder deadbands, which trips before the motor slips back). */
typedef struct {
    float    velocity_deg_s;      /* signed: sign = direction, |v| = seek speed  */
    float    stall_threshold_deg; /* following-error rise, output deg (0=auto)  */
    float    max_travel_deg;      /* safety: abort if no stop within this (0=def)*/
    float    backoff_deg;         /* retract this far off the stop after zeroing */
    uint16_t current_ma;          /* seek current, TMC only (0 = keep baseline)  */
} SmcHomeParams;

/* ACK / NACK payload */
typedef struct {
    uint8_t acked_msg_id;
    uint8_t result;     /* SmcResult */
} SmcAck;

/* MSG_TYPE_TELEMETRY payload (also the GET_STATUS reply) */
typedef struct {
    float    position_deg;          /* output-shaft angle                     */
    float    velocity_deg_s;        /* filtered output-shaft velocity         */
    float    target_deg;            /* current target (position mode)         */
    uint16_t commanded_current_ma;  /* what we told the driver                 */
    uint16_t measured_current_ma;   /* INA240 measured RMS-ish current         */
    uint8_t  loop_mode;             /* SmcLoopMode                            */
    uint8_t  motion_state;          /* SmcMotionState                         */
    uint8_t  driver_flags;          /* SmcDriverFlags bitfield                */
    uint8_t  fault_code;            /* SmcResult (last fault, 0 if none)      */
    uint32_t timestamp_ms;          /* board millis()                         */
    uint16_t driver_microsteps;     /* microsteps read back from the driver   */
    uint8_t  active_driver_type;    /* SmcDriverType the firmware booted with */
    uint16_t driver_current_ma;     /* per-phase RMS from cs_actual (0 if n/a) */
    uint16_t stall_load;            /* TMC StallGuard SG_RESULT (0..1023 for    */
                                    /* TMC2209/5160; higher = less load, drops  */
                                    /* toward 0 as load rises. 0 = n/a / A4988) */
    float    follow_error_deg;      /* commanded step position - encoder actual */
                                    /* (output deg, signed). Closed-loop         */
                                    /* following error / lost-step gauge. 0 when */
                                    /* no encoder (check ENCODER_OK flag).       */
} SmcTelemetry;

/* MSG_TYPE_CONFIG payload (GET_CONFIG reply) and SET_CONFIG_ALL command */
typedef struct {
    float    gear_ratio;
    float    motor_steps_per_rev;
    uint16_t microsteps;
    float    baseline_velocity_deg;   /* deg/s   */
    float    accel_deg_s2;
    uint16_t baseline_current_ma;
    uint16_t max_current_ma;
    float    target_tolerance_deg;
    float    mid_move_slip_deg;
    float    velocity_slip_tol;       /* deg/s   */
    uint8_t  loop_mode;               /* SmcLoopMode  */
    uint8_t  driver_type;             /* SmcDriverType */
    uint8_t  can_node_id;
    float    spread_threshold_deg_s;  /* switch StealthChop->SpreadCycle above  */
                                      /* this output speed; 0 = StealthChop only */
    uint8_t  invert_dir;              /* user axis-direction override; flips BOTH  */
                                      /* motor + encoder together (stays stable)   */
    uint8_t  encoder_invert;          /* flip encoder sign ONLY (motor<->encoder   */
                                      /* wiring alignment); auto-set by ALIGN_ENCODER */
    uint8_t  encoder_at_output;       /* 0 = encoder on MOTOR shaft (legacy: output */
                                      /* angle = encoder/gear_ratio); 1 = encoder on */
                                      /* the OUTPUT shaft (reads output deg directly, */
                                      /* not divided by gear_ratio)                  */
    uint8_t  i2c_addr;                /* 7-bit I2C slave address (Wire1 host bus). Set */
                                      /* live via SET_I2C_ADDR; unique per board when  */
                                      /* several share one SBC bus. Default 0x2A.      */
} SmcConfig;

/* WIFI_APPLY payload: enable STA + TCP port, then persist and (re)connect */
typedef struct {
    uint8_t  enable;    /* 0 = WiFi off, 1 = STA on */
    uint16_t tcp_port;  /* command/telemetry TCP server port (e.g. 3333) */
} SmcWifiApply;

/* MSG_TYPE_WIFI_STATUS payload (GET_WIFI reply) */
typedef struct {
    uint8_t  enabled;           /* WiFi enabled in config                 */
    uint8_t  state;             /* SmcWifiState                           */
    uint8_t  ip[4];             /* assigned STA IP, 0.0.0.0 if none        */
    int8_t   rssi;              /* dBm, 0 if not connected                 */
    uint16_t tcp_port;          /* server port                             */
    uint8_t  client_connected;  /* a TCP client is attached                */
    uint8_t  authed;            /* that client has passed AUTH             */
    uint8_t  auth_required;     /* a token is set (auth enforced)          */
} SmcWifiStatus;

/* MSG_TYPE_VERSION payload (GET_VERSION reply). NUL-padded ASCII.
 * The protocol version is not repeated here: it is already in every frame header. */
typedef struct {
    char fw_version[16];   /* SMC_FW_VERSION, e.g. "1.2.0"                     */
    char build_date[12];   /* compiler __DATE__, e.g. "Nov 10 2026"            */
    char build_time[9];    /* compiler __TIME__, e.g. "18:50:00"               */
} SmcVersion;

#pragma pack(pop)

/* ---- CRC16 (CCITT-FALSE): poly 0x1021, init 0xFFFF, no reflection ---- */
static inline uint16_t smc_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/*
 * Encode a frame into out (must hold >= SMC_MAX_FRAME bytes).
 * Returns total bytes written, or 0 on error (payload too large).
 */
static inline size_t smc_encode_frame(uint8_t msg_type, uint8_t msg_id,
                                      const uint8_t *payload, uint8_t len,
                                      uint8_t *out) {
    if (len > SMC_MAX_PAYLOAD) return 0;
    size_t n = 0;
    out[n++] = SMC_START_BYTE;
    out[n++] = SMC_PROTOCOL_VER;
    out[n++] = msg_type;
    out[n++] = msg_id;
    out[n++] = len;
    for (uint8_t i = 0; i < len; i++) out[n++] = payload ? payload[i] : 0;
    uint16_t crc = smc_crc16(out + 1, (size_t)(SMC_HEADER_LEN - 1) + len);
    out[n++] = (uint8_t)(crc >> 8);
    out[n++] = (uint8_t)(crc & 0xFF);
    return n;
}

#ifdef __cplusplus
}
#endif

#endif /* SMC_PROTOCOL_H */
