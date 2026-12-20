#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "smc_protocol.h"   // copy of the SMC's own protocol header (keep in sync)

// ---------------------------------------------------------------------------
//  SmcLink — talks to an UNMODIFIED SMC board using its own protocol.
//  Two transports, chosen in config.h (SMC_LINK):
//    SmcI2c : SMC is an I2C slave (Wire1, GPIO13/14, 0x2A). Framed bytes are
//             written; replies are polled back in 32-byte reads.   (default)
//    SmcCan : CAN 500 kbit/s via an SN65HVD230 on the controller.
// ---------------------------------------------------------------------------
class SmcLink {
 public:
  virtual ~SmcLink() {}
  virtual bool begin() = 0;
  virtual void service() = 0;                       // poll/drain RX; call every tick
  virtual bool send(uint8_t cmdId, const void* payload = nullptr, uint8_t len = 0) = 0;
  virtual const char* name() const = 0;
  virtual uint8_t cmdDivider() const { return 1; }  // send motion commands every N control ticks
  virtual void diag(char* buf, size_t n) const { buf[0] = 0; }   // link health, one line

  bool sendWaitAck(uint8_t cmdId, const void* payload = nullptr, uint8_t len = 0,
                   uint32_t timeoutMs = 600);       // setup-time only (blocking); covers an
                                                    // I2C slave re-init (400 ms)
  bool runVelocityDeg(float degPerSec) { return send(SMC_CMD_RUN_VELOCITY, &degPerSec, 4); }
  bool stop() { return send(SMC_CMD_STOP); }
  bool configureForBalancing();                     // RAM only, nothing saved on the SMC
  // True when the SMC accepted SET_CMD_TIMEOUT (firmware >= 1.4): it holds torque
  // at 0 deg/s and stops by itself if the controller goes silent.
  bool fw14() const { return fw14_; }
  // The velocity actually sent for a desired one (handles old/new SMC firmware).
  float shapeCommand(float degPerSec, int8_t& lastSign) const;

  bool haveTelemetry() const { return teleCount_ > 0; }
  uint32_t teleCount() const { return teleCount_; }
  uint32_t framesOk() const { return frames_; }
  virtual uint32_t crcErrors() const { return 0; }
  virtual uint32_t bytesIn() const { return 0; }     // I2C: non-padding bytes read
  virtual uint32_t reads() const { return 0; }       // I2C: read transactions
  virtual uint32_t shortReads() const { return 0; }  // I2C: reads that returned < 32 bytes
  virtual void dumpRaw(int) {}                       // I2C debug: hex-dump raw reads
  const SmcTelemetry& telemetry() const { return tele_; }
  uint32_t lastRxMs() const { return lastRxMs_; }
  uint32_t nackCount() const { return nacks_; }
  uint8_t lastNackResult() const { return lastNackRes_; }
  uint32_t txErrors() const { return txErr_; }
  bool followErrorValid() const {
    return (tele_.driver_flags & SMC_DF_ENCODER_OK) && (tele_.driver_flags & SMC_DF_ENC_MAGNET);
  }

 protected:
  void onFrame(uint8_t type, uint8_t id, const uint8_t* p, uint8_t len);
  SmcTelemetry tele_{};
  uint32_t teleCount_ = 0, lastRxMs_ = 0, nacks_ = 0, txErr_ = 0, frames_ = 0;
  uint8_t lastNackRes_ = 0;
  bool fw14_ = false;
  volatile uint8_t ackedId_ = 0xFF, ackedRes_ = 0xFF;
};

class SmcI2c : public SmcLink {
 public:
  SmcI2c(TwoWire& w, int sda, int scl, uint8_t addr, uint32_t hz)
      : w_(w), sda_(sda), scl_(scl), addr_(addr), hz_(hz) {}
  bool begin() override;
  void service() override;
  bool send(uint8_t cmdId, const void* payload, uint8_t len) override;
  const char* name() const override { return "I2C"; }
  uint8_t cmdDivider() const override { return SMC_I2C_CMD_DIV; }
  uint32_t crcErrors() const override { return crcErr_; }
  uint32_t bytesIn() const override { return bytesIn_; }
  uint32_t reads() const override { return reads_; }
  void dumpRaw(int n) override { dump_ = n; }   // debug: print the next n non-empty raw reads in hex
  uint32_t shortReads() const override { return shortReads_; }

 private:
  void feed(uint8_t b);
  TwoWire& w_;
  int sda_, scl_;
  uint8_t addr_;
  uint32_t hz_;
  uint32_t lastPollUs_ = 0, crcErr_ = 0, bytesIn_ = 0, reads_ = 0, shortReads_ = 0;
  volatile int dump_ = 0;
  // stream parser (mirror of the SMC's StreamFrameParser)
  enum St : uint8_t { WAIT, VER, TYPE, ID, LEN, PAY, CRC_HI, CRC_LO } st_ = WAIT;
  uint8_t hp_[4 + SMC_MAX_PAYLOAD];
  uint8_t len_ = 0, got_ = 0;
  uint16_t crc_ = 0;
};

class SmcCan : public SmcLink {
 public:
  SmcCan(int tx, int rx, uint8_t node) : tx_(tx), rx_(rx), node_(node) {}
  bool begin() override;
  void service() override;
  bool send(uint8_t cmdId, const void* payload, uint8_t len) override;
  const char* name() const override { return "CAN"; }
  void diag(char* buf, size_t n) const override;

 private:
  void onMultiFrame(const uint8_t* d, uint8_t dlc);
  int tx_, rx_;
  uint8_t node_;
  uint8_t mfBuf_[SMC_MAX_PAYLOAD];
  uint8_t mfType_ = 0, mfLen_ = 0, mfGot_ = 0, mfSeq_ = 0;
  bool mfActive_ = false;
  uint32_t busOffs_ = 0, unsticks_ = 0, pauseMs_ = 0;
  bool paused_ = false;
};

// ---------------------------------------------------------------------------
//  SmcAxis — makes the SMC look like an ideal velocity actuator.
//  Position is integrated from what was actually SENT: noise-free, no latency.
// ---------------------------------------------------------------------------
class SmcAxis {
 public:
  explicit SmcAxis(SmcLink& link) : link_(link) {}
  void setVelocity(float radPerSec, float dt);    // motor shaft [rad/s]
  void release();                                 // STOP (coils off via auto-enable)
  float position() const { return pos_; }
  float velocity() const { return wSent_; }
  void zero() { pos_ = 0; }
  void nudge(float dRad) { pos_ += dRad; }       // slow correction from the SMC step count

 private:
  SmcLink& link_;
  float pos_ = 0, wSent_ = 0;
  int8_t lastSign_ = 1;
  bool active_ = false;
  uint32_t tick_ = 0;
};

// ---------------------------------------------------------------------------
//  AS5600 (pendulum encoder on the controller's sensor I2C bus)
// ---------------------------------------------------------------------------
class AS5600 {
 public:
  bool begin(TwoWire& w, uint8_t addr);
  bool magnetOK();
  bool status(uint8_t& s);                        // STATUS reg: MD 0x20, ML 0x10, MH 0x08
  bool readRaw(uint16_t& raw);
  static float rawToRad(uint16_t raw) { return raw * (2.0f * PI / 4096.0f); }

 private:
  TwoWire* w_ = nullptr;
  uint8_t addr_ = 0;
  bool readReg16(uint8_t reg, uint16_t& v);
};

// ---------------------------------------------------------------------------
//  DelayPredictor - compensates the command -> motion delay.
//  A command sent now only moves the motor ~delay later, but the pendulum/tilt
//  sensor shows the present. The controller's own arm/wheel states, however,
//  are integrated from what it SENT, i.e. they already describe the future.
//  So we push the measured angle + rate forward by the same delay using the
//  linearised model  th'' = a*th + b*u  and the commands still "in flight".
//  Exact discretisation for a > 0 (unstable pendulum):
//    Phi = [cosh wT, sinh wT / w; w sinh wT, cosh wT],  w = sqrt(a)
//    Gam = b * [(cosh wT - 1) / w^2, sinh wT / w]
// ---------------------------------------------------------------------------
class DelayPredictor {
 public:
  void init(float a, float b, float dt, float delayMs) {
    float w = sqrtf(a), ch = coshf(w * dt), sh = sinhf(w * dt);
    p11_ = ch; p12_ = sh / w; p21_ = w * sh; p22_ = ch;
    g1_ = b * (ch - 1.0f) / (w * w); g2_ = b * sh / w;
    dt_ = dt;
    setDelayMs(delayMs);
  }
  void setDelayMs(float ms) {
    int n = (int)lroundf(ms / (dt_ * 1000.0f));
    steps_ = n < 0 ? 0 : (n > MAXN ? MAXN : n);
  }
  float delayMs() const { return steps_ * dt_ * 1000.0f; }
  void push(float u) { hist_[head_] = u; head_ = (head_ + 1) % MAXN; }   // every tick
  void reset() { memset(hist_, 0, sizeof(hist_)); }
  void predict(float th, float thd, float& thP, float& thdP) const {
    for (int i = steps_; i > 0; i--) {                     // oldest in-flight command first
      float u = hist_[(head_ - i + MAXN) % MAXN];
      float t1 = p11_ * th + p12_ * thd + g1_ * u;
      float t2 = p21_ * th + p22_ * thd + g2_ * u;
      th = t1; thd = t2;
    }
    thP = th; thdP = thd;
  }

 private:
  static constexpr int MAXN = 40;
  float p11_ = 1, p12_ = 0, p21_ = 0, p22_ = 1, g1_ = 0, g2_ = 0, dt_ = 0.002f;
  float hist_[MAXN] = {0};
  int head_ = 0, steps_ = 0;
};

// Link instance selected in config.h
SmcLink& smcLink();

inline float wrapPi(float a) {
  while (a > PI) a -= 2 * PI;
  while (a < -PI) a += 2 * PI;
  return a;
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
constexpr float DEG = PI / 180.0f;
bool readLine(String& out);
const char* smcResultName(uint8_t r);
