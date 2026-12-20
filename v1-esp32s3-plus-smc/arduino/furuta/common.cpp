#include "common.h"
#if SMC_LINK == SMC_LINK_CAN
#include "driver/twai.h"
#endif

// ============================== SmcLink (common) ==============================
void SmcLink::onFrame(uint8_t type, uint8_t id, const uint8_t* p, uint8_t len) {
  (void)id;
  frames_++;
  if ((type == SMC_MT_ACK || type == SMC_MT_NACK) && len >= 2) {
    lastRxMs_ = millis();
    ackedId_ = p[0];
    ackedRes_ = p[1];
    if (p[1] != SMC_OK) { nacks_++; lastNackRes_ = p[1]; }
  } else if (type == SMC_MT_TELEMETRY) {
    // fields are append-only across firmware versions: accept shorter structs
    memset(&tele_, 0, sizeof(tele_));
    memcpy(&tele_, p, len < sizeof(tele_) ? len : sizeof(tele_));
    teleCount_++;
    lastRxMs_ = millis();
  }
}

bool SmcLink::sendWaitAck(uint8_t cmdId, const void* payload, uint8_t len, uint32_t timeoutMs) {
  ackedId_ = 0xFF;
  if (!send(cmdId, payload, len)) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    service();
    if (ackedId_ == cmdId) { delay(5); return ackedRes_ == SMC_OK; }   // gentle pacing between setup commands
    delay(2);
  }
  return false;
}

bool SmcLink::configureForBalancing() {
  bool ok = true;
  auto step = [&](const char* n, bool r) { Serial.printf("#   %-22s %s\n", n, r ? "ACK" : "FAILED"); ok &= r; };
  stop();
  delay(20);
  service();
  uint8_t open = SMC_LOOP_OPEN;   // closed-loop velocity supervisor aborts on fast speed changes
  step("SET_LOOP_MODE open", sendWaitAck(SMC_CMD_SET_LOOP_MODE, &open, 1));
  SmcKinematics k{1.0f, 200.0f, (uint16_t)SMC_MICROSTEPS};       // direct drive
  step("SET_KINEMATICS 1:1", sendWaitAck(SMC_CMD_SET_KINEMATICS, &k, sizeof(k)));
  uint16_t ma = SMC_CURRENT_mA;
  step("SET_MAX_CURRENT", sendWaitAck(SMC_CMD_SET_MAX_CURRENT, &ma, 2));
  step("SET_CURRENT", sendWaitAck(SMC_CMD_SET_CURRENT, &ma, 2));
  float acc = SMC_ACCEL_DEG_S2;
  step("SET_ACCEL", sendWaitAck(SMC_CMD_SET_ACCEL, &acc, 4));
  float spread = SMC_SPREAD_DEG_S;
  step("SET_SPREAD_THRESH", sendWaitAck(SMC_CMD_SET_SPREAD_THRESH, &spread, 4));
  SmcTelemetryCfg tc{1, (uint16_t)SMC_TELEMETRY_HZ};
  step("ENABLE_TELEMETRY", sendWaitAck(SMC_CMD_ENABLE_TELEMETRY, &tc, sizeof(tc)));
  // Optional (SMC firmware >= 1.4). Older firmware NACKs it: not an error.
  uint16_t to = SMC_CMD_TIMEOUT_MS;
  fw14_ = sendWaitAck(SMC_CMD_SET_CMD_TIMEOUT, &to, 2);
  Serial.printf("#   %-22s %s\n", "SET_CMD_TIMEOUT",
                fw14_ ? "ACK (fw >= 1.4: watchdog on, true zero/hold)"
                      : "not supported (fw < 1.4: using +/-1 deg/s creep near zero)");
  return ok;
}

float SmcLink::shapeCommand(float deg, int8_t& lastSign) const {
  if (fw14_) {
    // New firmware holds torque at 0: send real zero inside a small band, so the
    // SMC never has to generate very slow (long-period) steps.
    return fabsf(deg) < SMC_ZERO_BAND_DEG_S ? 0.0f : deg;
  }
  // Old firmware: 0 = stop + coils off. Never send 0 while running.
  if (fabsf(deg) < SMC_MIN_CMD_DEG_S) return lastSign * SMC_MIN_CMD_DEG_S;
  lastSign = deg > 0 ? 1 : -1;
  return deg;
}

// ================================== SmcI2c ====================================
// Write = one framed command. Read = fixed 32-byte block from the SMC's TX ring
// (zero-padded when empty). Every command the SMC accepts produces an ACK frame,
// so we must keep reading or its 512-byte ring overflows and drops telemetry.
bool SmcI2c::begin() {
  bool ok = w_.begin(sda_, scl_, hz_);
  w_.setTimeOut(SMC_I2C_TIMEOUT_MS);
  return ok;
}

bool SmcI2c::send(uint8_t cmdId, const void* payload, uint8_t len) {
  uint8_t f[SMC_MAX_FRAME];
  size_t n = smc_encode_frame(SMC_MT_CMD, cmdId, (const uint8_t*)payload, len, f);
  if (!n) return false;
  for (int attempt = 0; attempt <= SMC_I2C_WRITE_RETRIES; attempt++) {
    w_.beginTransmission(addr_);
    w_.write(f, n);
    if (w_.endTransmission() == 0) return true;
    delayMicroseconds(300);              // slave still busy with the previous transaction
  }
  txErr_++;
  return false;
}

void SmcI2c::service() {
  uint32_t now = micros();
  if (now - lastPollUs_ < SMC_I2C_POLL_US) return;   // ~1 read per control tick
  lastPollUs_ = now;
  uint8_t n = w_.requestFrom((int)addr_, 32);
  reads_++;
  if (n != 32) {                 // aborted/short read: drop it and resync on the next frame start
    shortReads_++;
    while (w_.available()) w_.read();
    st_ = WAIT;
    return;
  }
  uint8_t raw[32];
  uint8_t m = 0;
  while (n-- && w_.available() && m < sizeof(raw)) {
    uint8_t b = (uint8_t)w_.read();
    raw[m++] = b;
  }
  for (uint8_t k = 0; k < m; k++) {
    if (raw[k]) bytesIn_++;
    feed(raw[k]);
  }
  if (dump_ > 0) {                     // debug: show exactly what the SMC sent
    bool any = false;
    for (uint8_t i = 0; i < m; i++) any |= raw[i] != 0;
    if (any) {
      dump_--;
      Serial.printf("RAW %5u:", (unsigned)reads_);
      for (uint8_t i = 0; i < m; i++) Serial.printf(" %02X", raw[i]);
      Serial.println();
    }
  }
}

void SmcI2c::feed(uint8_t b) {
  switch (st_) {
    case WAIT: if (b == SMC_START_BYTE) st_ = VER; break;
    case VER:
      if (b != SMC_PROTOCOL_VER) { st_ = (b == SMC_START_BYTE) ? VER : WAIT; break; }
      hp_[0] = b; st_ = TYPE; break;
    case TYPE: hp_[1] = b; st_ = ID; break;
    case ID: hp_[2] = b; st_ = LEN; break;
    case LEN:
      if (b > SMC_MAX_PAYLOAD) { st_ = WAIT; break; }
      hp_[3] = b; len_ = b; got_ = 0; st_ = len_ ? PAY : CRC_HI; break;
    case PAY: hp_[4 + got_++] = b; if (got_ >= len_) st_ = CRC_HI; break;
    case CRC_HI: crc_ = (uint16_t)b << 8; st_ = CRC_LO; break;
    case CRC_LO:
      crc_ |= b;
      if (smc_crc16(hp_, 4 + len_) == crc_) onFrame(hp_[1], hp_[2], &hp_[4], len_);
      else crcErr_++;
      st_ = WAIT;
      break;
  }
}

// ================================== SmcCan ====================================
#if SMC_LINK == SMC_LINK_CAN
#define CAN_MFCMD_OFFSET 0x10
#define CAN_ACK_OFFSET   0x20
#define CAN_MF_OFFSET    0x30
#define MF_FIRST 0x80
#define MF_LAST  0x40
#define MF_SEQ   0x3F

bool SmcCan::begin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)tx_, (gpio_num_t)rx_, TWAI_MODE_NORMAL);
  g.tx_queue_len = 16;
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

bool SmcCan::send(uint8_t cmdId, const void* payload, uint8_t len) {
  const uint8_t* p = (const uint8_t*)payload;
  if (len <= 7) {                                   // single frame at id N
    twai_message_t m = {};
    m.identifier = node_;
    m.data_length_code = 1 + len;
    m.data[0] = cmdId;
    if (len) memcpy(&m.data[1], p, len);
    bool ok = twai_transmit(&m, 0) == ESP_OK;
    if (!ok) txErr_++;
    return ok;
  }
  // multi-frame at N+0x10 (mirror of the SMC's TransportCAN::mfRxChunk)
  uint8_t off = 0, seq = 0;
  twai_message_t m = {};
  m.identifier = node_ + CAN_MFCMD_OFFSET;
  m.data[0] = MF_FIRST;
  m.data[1] = SMC_MT_CMD;
  m.data[2] = cmdId;
  m.data[3] = len;
  memcpy(&m.data[4], p, 4);
  m.data_length_code = 8;
  if (twai_transmit(&m, pdMS_TO_TICKS(5)) != ESP_OK) { txErr_++; return false; }
  off = 4; seq = 1;
  while (off < len) {
    uint8_t n = len - off > 7 ? 7 : len - off;
    twai_message_t c = {};
    c.identifier = node_ + CAN_MFCMD_OFFSET;
    c.data[0] = ((off + n >= len) ? MF_LAST : 0) | (seq & MF_SEQ);
    memcpy(&c.data[1], p + off, n);
    c.data_length_code = 1 + n;
    if (twai_transmit(&c, pdMS_TO_TICKS(5)) != ESP_OK) { txErr_++; return false; }
    off += n; seq++;
  }
  return true;
}

void SmcCan::service() {
  twai_status_info_t st;
  // "Lone node" lock-up: if the SMC drops off the bus (e.g. it went bus-off after a noise
  // burst), nobody ACKs our frames. An error-passive transmitter then retransmits the same
  // frame forever (ACK errors no longer raise its error count), keeping the bus busy so the
  // SMC can never finish its own bus-off recovery. Detect it, go quiet for 50 ms, restart.
  if (paused_) {
    if (millis() - pauseMs_ < 50) return;
    paused_ = false;
    twai_start();
    return;
  }
  if (twai_get_status_info(&st) == ESP_OK) {
    if (st.state == TWAI_STATE_BUS_OFF) { busOffs_++; twai_initiate_recovery(); return; }
    if (st.state == TWAI_STATE_STOPPED) { twai_start(); return; }
    if (st.state == TWAI_STATE_RUNNING && st.tx_error_counter >= 128 &&
        millis() - lastRxMs_ > 150 && millis() - pauseMs_ > 300) {
      twai_clear_transmit_queue();
      twai_stop();
      paused_ = true; pauseMs_ = millis(); unsticks_++;
      return;
    }
  }
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.data_length_code < 1) continue;
    if (rx.identifier == (uint32_t)(node_ + CAN_ACK_OFFSET) && rx.data_length_code >= 2)
      onFrame(SMC_MT_ACK, rx.data[0], rx.data, 2);
    else if (rx.identifier == (uint32_t)(node_ + CAN_MF_OFFSET))
      onMultiFrame(rx.data, rx.data_length_code);
  }
}

void SmcCan::diag(char* buf, size_t n) const {
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) { snprintf(buf, n, "CAN driver not running"); return; }
  const char* s = st.state == TWAI_STATE_RUNNING ? "running" : st.state == TWAI_STATE_BUS_OFF ? "BUS-OFF"
                : st.state == TWAI_STATE_RECOVERING ? "recovering" : "stopped";
  snprintf(buf, n, "CAN %s, tx_err %lu, rx_err %lu, bus_errors %lu, bus_off %lu, unstick %lu, tx_failed %lu",
           paused_ ? "paused" : s, (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
           (unsigned long)st.bus_error_count, (unsigned long)busOffs_, (unsigned long)unsticks_, (unsigned long)txErr_);
}

void SmcCan::onMultiFrame(const uint8_t* d, uint8_t dlc) {
  uint8_t ctrl = d[0], seq = ctrl & MF_SEQ;
  if (ctrl & MF_FIRST) {
    if (dlc < 4) { mfActive_ = false; return; }
    mfType_ = d[1]; mfLen_ = d[3]; mfGot_ = 0; mfSeq_ = seq;
    mfActive_ = mfLen_ <= SMC_MAX_PAYLOAD;
    uint8_t n = dlc - 4;
    if (n > mfLen_) n = mfLen_;
    if (mfActive_ && n) { memcpy(mfBuf_, &d[4], n); mfGot_ = n; }
  } else {
    if (!mfActive_) return;
    if (seq != ((mfSeq_ + 1) & MF_SEQ)) { mfActive_ = false; return; }
    mfSeq_ = seq;
    uint8_t n = dlc - 1;
    if (mfGot_ + n > mfLen_) n = mfLen_ - mfGot_;
    memcpy(mfBuf_ + mfGot_, &d[1], n);
    mfGot_ += n;
  }
  if ((ctrl & MF_LAST) && mfActive_) {
    mfActive_ = false;
    if (mfGot_ == mfLen_) onFrame(mfType_, 0, mfBuf_, mfLen_);
  }
}
#else
bool SmcCan::begin() { return false; }
void SmcCan::diag(char* buf, size_t n) const { snprintf(buf, n, "CAN not built"); }
void SmcCan::service() {}
bool SmcCan::send(uint8_t, const void*, uint8_t) { return false; }
void SmcCan::onMultiFrame(const uint8_t*, uint8_t) {}
#endif

// ----------------------------- link selection --------------------------------
SmcLink& smcLink() {
#if SMC_LINK == SMC_LINK_CAN
  static SmcCan link(PIN_CAN_TX, PIN_CAN_RX, SMC_NODE_ID);
#else
  static SmcI2c link(Wire1, PIN_SMC_SDA, PIN_SMC_SCL, SMC_I2C_ADDR, SMC_I2C_HZ);
#endif
  return link;
}

// ================================ SmcAxis ====================================
void SmcAxis::setVelocity(float w, float dt) {
  // Over I2C only every N-th call is sent; the SMC holds the last speed meanwhile.
  if (!active_ || (++tick_ % link_.cmdDivider()) == 0) {
    float deg = link_.shapeCommand(w / DEG, lastSign_);
    link_.runVelocityDeg(deg);
    wSent_ = deg * DEG;
  }
  pos_ += wSent_ * dt;          // integrate what the motor was actually told to do
  active_ = true;
}

void SmcAxis::release() {
  tick_ = 0;
  if (active_) link_.stop();
  wSent_ = 0;
  active_ = false;
}

// ================================= AS5600 ====================================
bool AS5600::readReg16(uint8_t reg, uint16_t& v) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom((int)addr_, 2) != 2) return false;
  v = ((uint16_t)w_->read() << 8) | w_->read();
  return true;
}

bool AS5600::begin(TwoWire& w, uint8_t addr) {
  w_ = &w;
  addr_ = addr;
  uint16_t conf;
  if (!readReg16(0x07, conf)) return false;
  conf &= ~((0x3u << 8) | (0x7u << 10));         // SF=2x, FTH=1: low latency
  conf |= (0x3u << 8) | (0x1u << 10);            // (volatile, nothing burned)
  w_->beginTransmission(addr_);
  w_->write(0x07);
  w_->write(conf >> 8);
  w_->write(conf & 0xFF);
  w_->endTransmission();
  return true;
}

bool AS5600::magnetOK() {
  w_->beginTransmission(addr_);
  w_->write(0x0B);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom((int)addr_, 1) != 1) return false;
  return (w_->read() & 0x20) != 0;
}

bool AS5600::status(uint8_t& s) {
  w_->beginTransmission(addr_);
  w_->write(0x0B);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom((int)addr_, 1) != 1) return false;
  s = w_->read();
  return true;
}

bool AS5600::readRaw(uint16_t& raw) {
  uint16_t v;
  if (!readReg16(0x0C, v)) return false;
  raw = v & 0x0FFF;
  return true;
}

// ================================== misc =====================================
bool readLine(String& out) {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (buf.length()) { out = buf; buf = ""; return true; }
    } else if (buf.length() < 96) {
      buf += c;
    }
  }
  return false;
}

const char* smcResultName(uint8_t r) {
  switch (r) {
    case SMC_OK: return "OK";
    case SMC_ERR_BAD_CRC: return "BAD_CRC";
    case SMC_ERR_UNKNOWN_CMD: return "UNKNOWN_CMD";
    case SMC_ERR_BAD_LENGTH: return "BAD_LENGTH";
    case SMC_ERR_OUT_OF_RANGE: return "OUT_OF_RANGE";
    case SMC_ERR_NOT_CLOSED: return "NOT_CLOSED";
    case SMC_ERR_BUSY: return "BUSY";
    case SMC_FAULT_STALL_ABORT: return "STALL_ABORT";
    case SMC_FAULT_VEL_ABORT: return "VEL_ABORT";
    case SMC_FAULT_HOME_ABORT: return "HOME_ABORT";
    case SMC_FAULT_CMD_TIMEOUT: return "CMD_TIMEOUT";
    default: return "?";
  }
}
