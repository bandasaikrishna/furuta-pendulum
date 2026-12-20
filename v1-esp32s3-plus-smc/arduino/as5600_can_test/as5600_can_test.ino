/*
 * AS5600 + SMC CAN check for the controller ESP32-S3 (Arduino IDE, esp32 core 3.x).
 *
 *   AS5600 : SDA GPIO8, SCL GPIO9, 3V3, GND, DIR -> GND           (I2C addr 0x36)
 *   CAN    : GPIO10 -> SN65HVD230 TXD, GPIO11 <- SN65HVD230 RXD,  500 kbit/s
 *   SMC    : CAN node id SMC_NODE (below). Common GND with the SMC.
 *
 * Open the Serial Monitor at 115200. It prints, every 200 ms:
 *   MAG  angle, magnet status (OK / TOO WEAK / TOO STRONG / NOT FOUND), AGC, magnitude
 *   SMC  latest telemetry (position, velocity, state, flags), ACK/NACK and frame counts
 * Serial commands:
 *   v  ask the SMC for its firmware version
 *   j  jog the motor: 90 deg/s for 1 s, then stop      (motor must be free to turn)
 *   s  stop the motor
 *   t  telemetry on/off
 */
#include <Wire.h>
#include "driver/twai.h"
#include "smc_protocol.h"

// ----------------------------------------------------------------- settings ---
static const uint8_t SMC_NODE   = 0x0A;  // SMC CAN node id (commands go to this id)
static const int     PIN_CAN_TX = 10, PIN_CAN_RX = 11;
static const int     PIN_SDA    = 8,  PIN_SCL    = 9;
static const uint8_t AS5600     = 0x36;

// CAN id layout used by the SMC: N = command, N+0x10 = multi-frame command,
// N+0x20 = ACK/NACK, N+0x30 = multi-frame reply (telemetry, version ...)
#define ID_CMD  (SMC_NODE)
#define ID_ACK  (SMC_NODE + 0x20)
#define ID_MF   (SMC_NODE + 0x30)
#define MF_FIRST 0x80
#define MF_LAST  0x40
#define MF_SEQ   0x3F

// --------------------------------------------------------------- AS5600 -------
static bool asRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(AS5600);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void printMagnet() {
  uint8_t st, agc, b[2];
  if (!asRead(0x0B, &st, 1)) { Serial.print("MAG  AS5600 NOT FOUND on I2C (check SDA/SCL/3V3/GND, pull-ups)  "); return; }
  asRead(0x1A, &agc, 1);
  asRead(0x1B, b, 2); uint16_t mag = ((b[0] & 0x0F) << 8) | b[1];
  asRead(0x0C, b, 2); uint16_t raw = ((b[0] & 0x0F) << 8) | b[1];
  bool md = st & 0x20, ml = st & 0x10, mh = st & 0x08;
  const char* verdict = !md ? "NO MAGNET" : mh ? "TOO STRONG (move away)" : ml ? "TOO WEAK (move closer)" : "OK";
  Serial.printf("MAG  angle %7.2f deg  magnet %-22s AGC %3u (ideal ~40-90)  magnitude %4u  ",
                raw * 360.0f / 4096.0f, verdict, (unsigned)agc, (unsigned)mag);
}

// ------------------------------------------------------------------ CAN -------
static uint32_t nAck = 0, nNack = 0, nTele = 0, nFrames = 0;
static uint8_t  lastNackCmd = 0, lastNackCode = 0;
static SmcTelemetry tele;
static bool haveTele = false, teleOn = true;

static uint8_t mfType, mfLen, mfGot, mfSeq;
static bool    mfActive = false;
static uint8_t mfBuf[SMC_MAX_PAYLOAD];

static bool canSend(uint8_t cmd, const void* p, uint8_t len) {   // payload <= 7 bytes
  twai_message_t m = {};
  m.identifier = ID_CMD;
  m.data_length_code = 1 + len;
  m.data[0] = cmd;
  if (len) memcpy(&m.data[1], p, len);
  esp_err_t e = twai_transmit(&m, pdMS_TO_TICKS(20));
  if (e != ESP_OK) Serial.printf("\n!! CAN transmit failed (%s) - check transceiver wiring / termination\n", esp_err_to_name(e));
  return e == ESP_OK;
}

static void onMessage(uint8_t type, const uint8_t* d, uint8_t len) {
  if (type == SMC_MT_TELEMETRY && len >= sizeof(SmcTelemetry)) {
    memcpy(&tele, d, sizeof(SmcTelemetry)); haveTele = true; nTele++;
  } else if (type == SMC_MT_VERSION && len >= sizeof(SmcVersion)) {
    SmcVersion v; memcpy(&v, d, sizeof v);
    Serial.printf("\n>> SMC firmware %.16s  built %.12s %.9s\n", v.fw_version, v.build_date, v.build_time);
  }
}

static void onMultiFrame(const uint8_t* d, uint8_t dlc) {
  uint8_t ctrl = d[0], seq = ctrl & MF_SEQ;
  if (ctrl & MF_FIRST) {
    if (dlc < 4) { mfActive = false; return; }
    mfType = d[1]; mfLen = d[3]; mfGot = 0; mfSeq = seq;
    mfActive = mfLen <= SMC_MAX_PAYLOAD;
    uint8_t n = dlc - 4; if (n > mfLen) n = mfLen;
    if (mfActive && n) { memcpy(mfBuf, &d[4], n); mfGot = n; }
  } else {
    if (!mfActive) return;
    if (seq != ((mfSeq + 1) & MF_SEQ)) { mfActive = false; return; }
    mfSeq = seq;
    uint8_t n = dlc - 1; if (mfGot + n > mfLen) n = mfLen - mfGot;
    memcpy(mfBuf + mfGot, &d[1], n); mfGot += n;
  }
  if ((ctrl & MF_LAST) && mfActive) { mfActive = false; if (mfGot == mfLen) onMessage(mfType, mfBuf, mfLen); }
}

static void canService() {
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_BUS_OFF) { twai_initiate_recovery(); return; }
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    nFrames++;
    if (rx.identifier == ID_ACK && rx.data_length_code >= 2) {
      if (rx.data[1] == SMC_OK) nAck++; else { nNack++; lastNackCmd = rx.data[0]; lastNackCode = rx.data[1]; }
    } else if (rx.identifier == ID_MF) {
      onMultiFrame(rx.data, rx.data_length_code);
    }
  }
}

static void printSmc() {
  twai_status_info_t st; twai_get_status_info(&st);
  if (!nFrames) {
    Serial.printf("SMC  NO REPLY from node 0x%02X  (tx_err %lu, rx_err %lu, bus %s) - check CANH/CANL, 120R, node id, SMC power",
                  SMC_NODE, (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
                  st.state == TWAI_STATE_RUNNING ? "running" : st.state == TWAI_STATE_BUS_OFF ? "BUS-OFF" : "recovering");
    return;
  }
  Serial.printf("SMC  ack %lu nack %lu tele %lu ", (unsigned long)nAck, (unsigned long)nNack, (unsigned long)nTele);
  if (nNack) Serial.printf("(last NACK cmd 0x%02X code %u) ", lastNackCmd, lastNackCode);
  if (haveTele)
    Serial.printf("| pos %8.2f deg  vel %7.1f deg/s  state %u  fault %u  enc %s",
                  tele.position_deg, tele.velocity_deg_s, tele.motion_state, tele.fault_code,
                  (tele.driver_flags & SMC_DF_ENCODER_OK) ? ((tele.driver_flags & SMC_DF_ENC_MAGNET) ? "ok" : "no-magnet") : "none");
}

static void setTelemetry(bool on) {
  SmcTelemetryCfg c = { (uint8_t)on, 10 };
  canSend(SMC_CMD_ENABLE_TELEMETRY, &c, sizeof c);
  teleOn = on;
}

// ------------------------------------------------------------- setup/loop -----
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n# AS5600 + SMC CAN test");

  Wire.begin(PIN_SDA, PIN_SCL, 400000);

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK || twai_start() != ESP_OK)
    Serial.println("!! TWAI (CAN) driver failed to start");
  else
    Serial.printf("# CAN up at 500 kbit/s, SMC node 0x%02X\n", SMC_NODE);

  canSend(SMC_CMD_GET_VERSION, nullptr, 0);
  delay(50);
  setTelemetry(true);
  Serial.println("# commands: v version | j jog 90 deg/s for 1 s | s stop | t telemetry on/off");
}

void loop() {
  canService();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'v') canSend(SMC_CMD_GET_VERSION, nullptr, 0);
    else if (c == 's') canSend(SMC_CMD_STOP, nullptr, 0);
    else if (c == 't') setTelemetry(!teleOn);
    else if (c == 'j') {
      float v = 90.0f;
      Serial.println("\n>> jog +90 deg/s for 1 s");
      canSend(SMC_CMD_RUN_VELOCITY, &v, sizeof v);
      uint32_t t0 = millis();
      while (millis() - t0 < 1000) { canService(); delay(5); }
      v = 0.0f;
      canSend(SMC_CMD_RUN_VELOCITY, &v, sizeof v);
    }
  }

  static uint32_t last = 0;
  if (millis() - last >= 200) {
    last = millis();
    printMagnet();
    Serial.print(" || ");
    printSmc();
    Serial.println();
  }
}
