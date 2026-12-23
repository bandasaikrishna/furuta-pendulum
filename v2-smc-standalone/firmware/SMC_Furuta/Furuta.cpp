// =============================================================================
//  Rotary (Furuta) inverted pendulum - SMC STANDALONE firmware
//
//  The SMC board sits on the arm. Its own AS5600 reads the pendulum magnet, its
//  TMC2209 drives the arm motor, and the balance / swing-up control runs right
//  here at 500 Hz. No second ESP32, no CAN.
//
//  Commands work the same over USB (Serial Monitor, any baud, "Newline") and
//  over WiFi (telnet / PuTTY "Raw" or "Telnet" to the board's address, port 23).
//  Type  help  for the list. Every tuning value is a named parameter:
//      params            list them        set <name> <value>   change live
//      save              keep in flash    defaults             factory values
// =============================================================================
#include "Furuta.h"
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_system.h>
#include "Config.h"
#include "ConfigStore.h"
#include "DriverTMC2209.h"
#include "DriverTMC5160.h"
#include "DriverA4988.h"
#include "StatusLed.h"
#include "Axis.h"
#include "Params.h"
#include "Console.h"
#include "Net.h"
#include "Version.h"
#include <ESPmDNS.h>
#include "WebPage.h"

// ------------------------------------------------------------------ helpers --
static constexpr float DEG = PI / 180.0f;
static inline float wrapPi(float a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static const float DT = 0.002f;          // 500 Hz
static const int   DT_MS = 2;
static const uint8_t AS5600_ADDR = 0x36;

// ------------------------------------------------------------------ hardware --
static HardwareSerial SerialTMC(1);
static DriverTMC2209 gTmc2209(SerialTMC, PIN_CFG1_A, PIN_CFG1_B, PIN_CFG4, PIN_CFG3, PIN_CFG2,
                              TMC_RSENSE, TMC_UART_ADDR);
static DriverTMC5160 gTmc5160(PIN_CFG4, PIN_CFG2, PIN_CFG3, PIN_CFG1_A, TMC5160_RSENSE);
static DriverA4988   gA4988(PIN_CFG3, PIN_CFG2, PIN_CFG4, PIN_CFG1_A);
static DriverBase   *gDriver = &gTmc2209;
static bool driverOk = false, encFound = false;
static Axis axis;
static StatusLed led;

// ------------------------------------------------------- pendulum AS5600 ----
static bool encReg16(uint8_t reg, uint16_t &v) {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)AS5600_ADDR, 2) != 2) return false;
    v = ((uint16_t)Wire.read() << 8) | Wire.read();
    return true;
}
static bool encBegin() {
    // slow filter + fast-filter threshold from the parameters (RAM only, nothing burned)
    uint16_t conf;
    if (!encReg16(0x07, conf)) return false;
    int f = (int)P.enc_sf;
    uint16_t sf = f >= 16 ? 0 : f >= 8 ? 1 : f >= 4 ? 2 : 3;
    uint16_t fth = (uint16_t)P.enc_fth & 7;
    conf &= ~((0x3u << 8) | (0x7u << 10));
    conf |= (sf << 8) | (fth << 10);
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x07);
    Wire.write(conf >> 8);
    Wire.write(conf & 0xFF);
    Wire.endTransmission();
    return true;
}
static bool encStatus(uint8_t &s) {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)AS5600_ADDR, 1) != 1) return false;
    s = Wire.read();
    return true;
}
static bool encRaw(uint16_t &raw) {
    uint16_t v;
    if (!encReg16(0x0C, v)) return false;
    raw = v & 0x0FFF;
    return true;
}

// ------------------------------------------------------- delay predictor ----
// The pendulum sensor shows the present, but a speed sent now only moves the arm
// a few ms later (step planner look-ahead, driver, belt/shaft). The arm states are
// integrated from what was SENT, i.e. they already describe the future, so the
// measured angle + rate are pushed forward by the same delay with the linear model
// th'' = a*th + b*u and the commands still "in flight".
class DelayPredictor {
public:
    void init(float a, float b, float dt, float delayMs) {
        float w = sqrtf(a), ch = coshf(w * dt), sh = sinhf(w * dt);
        p11 = ch; p12 = sh / w; p21 = w * sh; p22 = ch;
        g1 = b * (ch - 1.0f) / (w * w); g2 = b * sh / w;
        dtS = dt;
        setDelayMs(delayMs);
    }
    void setDelayMs(float ms) {
        int n = (int)lroundf(ms / (dtS * 1000.0f));
        steps = n < 0 ? 0 : (n > MAXN ? MAXN : n);
    }
    float delayMs() const { return steps * dtS * 1000.0f; }
    void push(float u) { hist[head] = u; head = (head + 1) % MAXN; }
    void predict(float th, float thd, float &thP, float &thdP) const {
        for (int i = steps; i > 0; i--) {
            float u = hist[(head - i + MAXN) % MAXN];
            float t1 = p11 * th + p12 * thd + g1 * u;
            float t2 = p21 * th + p22 * thd + g2 * u;
            th = t1; thd = t2;
        }
        thP = th; thdP = thd;
    }
private:
    static constexpr int MAXN = 40;
    float p11 = 1, p12 = 0, p21 = 0, p22 = 1, g1 = 0, g2 = 0, dtS = 0.002f;
    float hist[MAXN] = {0};
    int head = 0, steps = 0;
};
static DelayPredictor pred;

// ------------------------------------------------------------------- state --
enum Mode : uint8_t { IDLE, ARMED, BALANCE, SWINGUP, SIGNTEST, CALIB, MOVETEST, STILLTEST, MAGTEST, MOTORDIAG, LAGTEST };
static const char *MODE_NAME[] = {"IDLE", "ARMED", "BALANCE", "SWINGUP", "SIGNTEST", "CALIB", "MOVETEST", "STILLTEST", "MAGTEST", "MOTORDIAG", "LAGTEST"};
static volatile Mode mode = IDLE;
static volatile Mode reqMode = IDLE;
static volatile bool modeRequested = false, reqZero = false;
static bool running(Mode m) { return m == BALANCE || m == SWINGUP || m == SIGNTEST || m == MOVETEST || m == LAGTEST; }

// calibration (NVS "furuta": down, dir, trim, cal)
static volatile float rawDown = 0, pendDir = 1, trim = 0;
static volatile bool calibrated = false, saveCal = false;

static volatile bool tgtNew = false, tgtRel = false;
static volatile float tgtDeg = 0, tgtSpeed = 45;
static volatile uint32_t balMs = 0, runT0 = 0;

static volatile bool resDone = false;
static volatile float resA = 0, resB = 0;
static volatile uint8_t magStatus = 0;
static volatile bool magRead = false;
// magnet diagnosis ('mag'): 2 s of raw angles + the AS5600 field registers
static const int MAG_N = 1000;
static uint16_t magBuf[MAG_N], magBufF[MAG_N];
static volatile uint32_t glitchTotal = 0;
static volatile int magGlitch = 0;
// 'lag' test: 1.5 s of pendulum angle, executed arm angle and commanded acceleration
static const int LAG_N = 750;
static float lagTh[LAG_N], lagSt[LAG_N], lagU[LAG_N];
struct MagStats { float pp, slowPP, fastRms; int jumps; };
static MagStats magAnalyse(const uint16_t *buf);
static volatile uint8_t magAgc = 0, magConfHi = 0;
static volatile uint16_t magMag = 0;
static volatile int magErr = 0;
static volatile float tTheta = 0, tAlpha = 0, tU = 0, tW = 0, tThd = 0, tSteps = 0;
static volatile uint32_t tLoopUs = 0, tLoopMaxUs = 0, tLate = 0, i2cErrTotal = 0;
static volatile bool otaStop = false;

// ----- live samples: control task -> console task (single producer / consumer)
struct Sample { uint32_t ms; float th, al, u, w, thd, steps; uint8_t mode; };
static const int SN = 512;               // ~1 s at 500 Hz
static Sample ring[SN];
static volatile uint32_t ringHead = 0;   // total samples written

// ----- flight recorder: last 4 s of every run at 100 Hz, printed when it ends
struct Rec { uint16_t t; int16_t th, thd, al, sp, w, u; uint8_t m; };
static const int REC_N = 400;
static Rec rec[REC_N];
static volatile int recHead = 0, recCount = 0;
static volatile bool recDump = false;

static void post(const char *s) { Console::post(s); }

void furutaStopForOta() { otaStop = true; mode = IDLE; }

// ============================================================ control task ===
static void controlTask(void *) {
    float a_lpf = 0, lpfHzNow = -1;
    float w = 0, thPrev = 0, thd = 0;
    bool first = true;
    int calN = 0; float calS = 0, calC = 0, calMin = 0, calMax = 0;
    int tT = 0; float tTh0 = 0, tDth = 0, mvPeak = 0, mvP0 = 0, stMin = 0, stMax = 0;
    int suT = 0;
    float suCenter = 0;
    float tgt = 0, rp = 0, rv = 0; bool moving = false;
    int nearMiss = 0, nmT = 0; float thdPrev = 0;
    bool fromSwing = false; int suTries = 0;
    float stillS = 0, stillC = 0; int stillN = 0;
    uint16_t raw = 0;
    int i2cErr = 0;
    float nHzNow = -1, nQNow = -1, nb0 = 1, nb1 = 0, nb2 = 0, na1 = 0, na2 = 0;
    float nx1 = 0, nx2 = 0, ny1 = 0, ny2 = 0;
    float delayNow = -1;
    float stepsAtStart = 0;
    int recSub = 0;
    Mode prev = IDLE;
    pred.init(9.81f / P.pend_le, -P.arm_r * P.arm_eff / P.pend_le, DT, P.delay_ms);

    TickType_t last = xTaskGetTickCount();
    for (;;) {
        // If a cycle ran late, do NOT run the missed cycles back-to-back: the
        // controller assumes 2 ms per cycle, so catching up would make the arm
        // command run ahead of real time. Skip them and restart the clock.
        if (xTaskDelayUntil(&last, pdMS_TO_TICKS(DT_MS)) == pdFALSE) { tLate++; last = xTaskGetTickCount(); }
        uint32_t t0 = micros();

        // ---- settings changed from the console ----
        uint8_t f = Params::changedFlags;
        if (f) {
            Params::changedFlags = 0;
            if (f & PF_MOTOR) axis.applySettings(mode == IDLE && !axis.active());
            if ((f & PF_ENC) && encFound) encBegin();
            if (f & PF_PRED) { pred.init(9.81f / P.pend_le, -P.arm_r * P.arm_eff / P.pend_le, DT, P.delay_ms); delayNow = P.delay_ms; }
        }
        if (delayNow != P.delay_ms) { delayNow = P.delay_ms; pred.setDelayMs(delayNow); }
        if (nHzNow != P.notch_hz || nQNow != P.notch_q) {
            nHzNow = P.notch_hz; nQNow = P.notch_q;
            if (nHzNow > 0) {
                float w0 = 2 * PI * nHzNow * DT, al = sinf(w0) / (2 * nQNow), c0 = cosf(w0), a0 = 1 + al;
                nb0 = 1 / a0; nb1 = -2 * c0 / a0; nb2 = 1 / a0; na1 = -2 * c0 / a0; na2 = (1 - al) / a0;
            } else { nb0 = 1; nb1 = nb2 = na1 = na2 = 0; }
        }
        if (lpfHzNow != P.thd_lpf_hz) { lpfHzNow = P.thd_lpf_hz; a_lpf = DT / (DT + 1.0f / (2 * PI * lpfHzNow)); }
        if (magRead) { uint8_t s = 0; encStatus(s); magStatus = s; magRead = false; }
        if (reqZero) { reqZero = false; axis.zero(); }

        // ---- mode requests ----
        if (modeRequested) {
            modeRequested = false;
            Mode m = reqMode;
            if ((m == ARMED || m == SWINGUP || m == SIGNTEST) && !calibrated) {
                post("# NOT CALIBRATED: run the guided setup 'w' (or hang still and send 'c')");
            } else if (m != IDLE && !encFound) {
                post("# pendulum AS5600 not found - check the magnet cap / board, then reboot");
            } else {
                if (m == CALIB) { calN = 0; calS = calC = 0; calMin = 1e9; calMax = -1e9; trim = 0; }
                if (m == ARMED || m == SWINGUP) balMs = 0;
                if ((m == ARMED || m == SWINGUP) && stillN >= 250) {
                    float est = atan2f(stillS, stillC);
                    float off = wrapPi(est - rawDown);
                    if (fabsf(off) > P.down_slip * DEG) {
                        rawDown = est; saveCal = true;
                        char b[160];
                        snprintf(b, sizeof b, "# !! hanging position moved %+.1f deg since calibration (magnet cap slipped?)"
                                              " -> re-zeroed and saved. Tighten the magnet cap.", off / DEG);
                        post(b);
                    }
                }
                if (m == SIGNTEST || m == MOVETEST || m == STILLTEST || m == MAGTEST || m == LAGTEST) { tT = 0; resDone = false; }
                if (m == SWINGUP || m == SIGNTEST || m == MOVETEST || m == LAGTEST) w = 0;
                if (m == SWINGUP) {
                    suT = 0; suTries = 0; nearMiss = 0; nmT = 0;
                    suCenter = axis.position();
                    if (fabsf(suCenter) > 60 * DEG) {
                        char b[140];
                        snprintf(b, sizeof b, "# note: arm at %+.0f deg - the swing needs ~80 deg each side; the cable limit may stop it. Centre + 'z' first",
                                 suCenter / DEG);
                        post(b);
                    }
                }
                if (m == ARMED) fromSwing = false;
                mode = m;
            }
        }

        // ---- pendulum sensor ----
        if (!encRaw(raw)) {
            i2cErrTotal++;
            if (++i2cErr > 5 && mode != IDLE) { mode = IDLE; post("# STOP: pendulum AS5600 not answering (I2C)"); }
        } else i2cErr = 0;
        float rawRad = raw * (2 * PI / 4096.0f);
        // spike filter: a single reading far from where the pendulum can be (last angle +
        // rate * dt) is replaced by that prediction; two in a row = real motion, accepted
        {
            static float rawF = 0;
            static bool havePrev = false, lastRej = false;
            if (havePrev && P.enc_glitch > 0) {
                float pr = wrapPi(rawF + pendDir * thd * DT);
                if (fabsf(wrapPi(rawRad - pr)) > P.enc_glitch * DEG && !lastRej) {
                    rawRad = pr < 0 ? pr + 2 * PI : pr;
                    lastRej = true;
                    glitchTotal++;
                    if (mode == MAGTEST) magGlitch++;
                } else lastRej = false;
            }
            rawF = rawRad;
            havePrev = true;
        }
        float th = wrapPi(pendDir * wrapPi(rawRad - rawDown) + PI);   // 0 = upright, +/-180 = hanging
        if (first) { thPrev = th; first = false; }
        thd += a_lpf * (wrapPi(th - thPrev) / DT - thd);
        thPrev = th;
        float alpha = axis.position();
        if (fabsf(thd) < 0.05f && fabsf(wrapPi(th - PI)) < 30 * DEG) {
            if (stillN >= 250) { stillS *= 0.996f; stillC *= 0.996f; } else stillN++;
            stillS += sinf(rawRad); stillC += cosf(rawRad);
        } else { stillN = 0; stillS = stillC = 0; }

        // ---- controller / test modes ----
        float u = 0;
        bool wDirect = false;
        switch (mode) {
        case CALIB: {
            calS += sinf(rawRad); calC += cosf(rawRad);
            float d = wrapPi(rawRad - atan2f(calS, calC)) / DEG;
            if (calN > 10) { calMin = fminf(calMin, d); calMax = fmaxf(calMax, d); }
            if (++calN >= 250) {
                resA = calMax - calMin;
                if (resA < 1.5f) { rawDown = atan2f(calS, calC); calibrated = true; saveCal = true; }
                resDone = true;
                mode = IDLE;
            }
            break;
        }
        case STILLTEST:
            if (tT == 0) { stMin = 1e9; stMax = -1e9; tTh0 = rawRad; }
            { float dd = wrapPi(rawRad - tTh0) / DEG; stMin = fminf(stMin, dd); stMax = fmaxf(stMax, dd); }
            if (++tT >= 500) { resA = stMax - stMin; resB = rawRad / DEG; resDone = true; mode = IDLE; }
            break;
        case MAGTEST:
            if (tT == 0) {
                uint8_t s = 0; uint16_t v = 0;
                encStatus(s); magStatus = s;
                magErr = 0; magGlitch = 0;
                Wire.beginTransmission(AS5600_ADDR); Wire.write(0x1A);
                if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)AS5600_ADDR, 1) == 1) magAgc = Wire.read();
                if (encReg16(0x1B, v)) magMag = v & 0x0FFF;
                if (encReg16(0x07, v)) magConfHi = v >> 8;
            }
            if (i2cErr) magErr++;
            magBuf[tT] = raw;
            magBufF[tT] = (uint16_t)lroundf(rawRad * (4096.0f / (2 * PI))) & 0x0FFF;
            if (++tT >= MAG_N) { resDone = true; mode = IDLE; }
            break;
        case LAGTEST: {
            // 2 cycles of arm shaking at 2.5 Hz (0..30 deg), then 0.7 s of rest; the
            // console fits the hanging pendulum's reaction to find delay and strength
            const float f = 2.5f, A = (30.0f * DEG) * PI * f;
            float t = tT * DT;
            if (tT == 0) { tTh0 = th; mvP0 = axis.stepPosition(); }
            float wn = t < 2.0f / f ? A * sinf(2 * PI * f * t) : 0.0f;
            lagU[tT] = (wn - w) / DT;
            lagTh[tT] = wrapPi(th - tTh0);
            lagSt[tT] = axis.stepPosition() - mvP0;
            wDirect = true;
            w = wn;
            if (++tT >= LAG_N) { resDone = true; mode = IDLE; }
            break;
        }
        case MOVETEST: {
            // arm out +30 deg and back in 1 s (sine velocity); the step count is the result
            const float T = 1.0f, A = (30.0f * DEG) * PI / T;
            float t = tT * DT;
            if (tT == 0) { mvP0 = axis.stepPosition(); mvPeak = 0; }
            float p = (axis.stepPosition() - mvP0) / DEG;
            if (fabsf(p) > fabsf(mvPeak)) mvPeak = p;
            wDirect = true;
            w = t < T ? A * sinf(2 * PI * t / T) : 0.0f;
            if (++tT * DT_MS > 1600) {
                resA = mvPeak; resB = (axis.stepPosition() - mvP0) / DEG; resDone = true; mode = IDLE;
            }
            break;
        }
        case ARMED:
            if (fabsf(th - trim) < P.catch_deg * DEG) { w = 0; mode = BALANCE; post("# caught -> BALANCE (send x to stop)"); }
            break;
        case SWINGUP: {
            float E = 0.5f * P.su_le * thd * thd + 9.81f * (cosf(th) - 1.0f);
            float c = cosf(th);
            nmT++;
            if (thdPrev * thd < 0 && fabsf(th) < 50 * DEG && nmT * DT_MS > 200) { nearMiss++; nmT = 0; }
            thdPrev = thd;
            bool relax = nearMiss >= 2 && E < 0;
            float gate = relax ? clampf((0.77f - c) / 0.27f, 0.0f, 1.0f)
                               : (E > P.su_egate ? clampf(-c * 3.0f, 0.0f, 1.0f) : 1.0f);
            u = P.su_a * clampf(3.0f * (E - P.su_eref), -1.0f, 1.0f) * tanhf(thd * c / 0.5f) * gate;
            bool atRest = E < -19.3f && c < -0.97f;
            if (atRest) suT++; else suT = 0;
            if (suT > 0 && (suT % 750) < 40) u += P.su_kick;      // 80 ms kick every 1.5 s from rest
            u += -P.su_ka * (alpha - suCenter) - P.su_kad * w;
            { float um = fmaxf(P.su_a, P.su_kick); u = clampf(u, -um, um); }
            // arm brake: a flying arm after a missed catch must stop before the cable limit
            float brakeAt = (P.arm_limit - 20) * DEG;
            if (fabsf(w) > 12.0f || (alpha * w > 0 && fabsf(alpha) + w * w / (2 * 60.0f) > brakeAt))
                u = w > 0 ? -P.u_max : P.u_max;
            if (((fabsf(th - trim) < P.su_catch_deg * DEG && E > P.su_emin) || fabsf(th - trim) < P.catch_deg * DEG) &&
                E < P.su_emax && fabsf(w) < 3.0f && fabsf(alpha - suCenter) < P.su_arm_win * DEG) {
                mode = BALANCE; balMs = 0; fromSwing = true;
                char b[120];
                snprintf(b, sizeof b, "# swing-up done -> BALANCE (arm %.0f deg, arm speed %.0f deg/s, pend rate %.0f deg/s)",
                         alpha / DEG, w / DEG, thd / DEG);
                post(b);
            }
            break;
        }
        case BALANCE: {
            float thP, thdP;
            balMs += DT_MS;
            if (balMs > 1000 && fabsf(th) < 5 * DEG) {
                trim += (th - trim) * DT / P.trim_tau;
                trim -= P.arm_hold_ki * (alpha - rp) * DT;
                trim = clampf(trim, -6 * DEG, 6 * DEG);
            }
            pred.predict(th - trim, thd, thP, thdP);
            float k[4];
            float bl = !fromSwing || balMs >= 1500 ? 1.0f : (balMs <= 1000 ? 0.0f : (balMs - 1000) / 500.0f);
            for (int i = 0; i < 4; i++) k[i] = P.kc[i] + (P.k[i] - P.kc[i]) * bl;
            float lim = P.move_limit;
            if (balMs == (uint32_t)DT_MS) {
                rp = alpha;                                   // no step in the arm reference at the catch
                tgt = fromSwing ? clampf(suCenter, -lim * DEG, lim * DEG) : 0.0f;
                rv = 0; moving = fabsf(tgt - rp) > 0.5f * DEG; tgtNew = false;
            }
            if (tgtNew) {
                tgtNew = false;
                float t = tgtRel ? tgt / DEG + tgtDeg : tgtDeg;
                if (t > lim || t < -lim) {
                    char b[96]; snprintf(b, sizeof b, "# arm target limited to %+.0f deg (move_limit)", t > 0 ? lim : -lim); post(b);
                }
                tgt = clampf(t, -lim, lim) * DEG; moving = true;
            }
            if (balMs > 1500) {
                const float amax = P.move_accel * DEG, vmax = tgtSpeed * DEG;
                float e = tgt - rp;
                float vdes = (e > 0 ? 1.0f : -1.0f) * fminf(vmax, sqrtf(2.0f * amax * fabsf(e)));
                rv += clampf(vdes - rv, -amax * DT, amax * DT);
                rp += rv * DT;
                if (fabsf(e) < 0.05f * DEG && fabsf(rv) < 2.0f * DEG) { rp = tgt; rv = 0; }
                if (moving && rp == tgt) {
                    moving = false;
                    char b[64]; snprintf(b, sizeof b, "# arm target %+.0f deg reached", tgt / DEG); post(b);
                }
            }
            u = -(k[0] * (alpha - rp) + k[1] * (w - rv) + k[2] * thP + k[3] * thdP);
            if (balMs == (uint32_t)DT_MS) { nx1 = nx2 = ny1 = ny2 = u; }
            {
                float y = nb0 * u + nb1 * nx1 + nb2 * nx2 - na1 * ny1 - na2 * ny2;
                nx2 = nx1; nx1 = u; ny2 = ny1; ny1 = y; u = y;
            }
            if (balMs > 3000) suTries = 0;
            float lostAt = (P.arm_limit - 20) * DEG;
            bool armLost = alpha * w > 0 && fabsf(alpha) + w * w / (2 * 200.0f) > lostAt;
            if (fabsf(th) > P.fall_deg * DEG || (fromSwing && armLost)) {
                char b[140];
                if (fromSwing && suTries < (int)P.su_retries) {
                    suTries++; mode = SWINGUP; suT = 0; nearMiss = 0; nmT = 0;
                    snprintf(b, sizeof b, "# catch missed after %.1f s (arm %.0f deg) -> swinging again (try %d of %d)",
                             balMs / 1000.0f, alpha / DEG, suTries, (int)P.su_retries);
                } else {
                    mode = IDLE;
                    if (fabsf(th) > P.fall_deg * DEG)
                        snprintf(b, sizeof b, "# STOP: pendulum fell past %.0f deg after %.1f s (arm at %.0f deg). Arm back: pos 0, then x",
                                 P.fall_deg, balMs / 1000.0f, alpha / DEG);
                    else
                        snprintf(b, sizeof b, "# STOP: catch heading for the cable limit (arm at %.0f deg)", alpha / DEG);
                }
                post(b);
            }
            break;
        }
        case SIGNTEST: {
            // +100 rad/s^2 for 60 ms then -100 for 60 ms: a hanging pendulum lags the arm,
            // so (with the right direction) theta must INCREASE
            // The reaction is read as the first clear excursion (> 0.5 deg) in the first
            // 200 ms, or the largest one if none is that big (robust to command delay).
            if (tT == 0) { tTh0 = th; tDth = 0; mvP0 = axis.stepPosition(); mvPeak = 0; }
            int ms = tT * DT_MS;
            u = ms < 60 ? 100.0f : (ms < 120 ? -100.0f : 0.0f);
            {
                float d = wrapPi(th - tTh0);
                if (ms <= 200 && fabsf(tDth) < 0.5f * DEG && fabsf(d) > fabsf(tDth)) tDth = d;
                float a = (axis.stepPosition() - mvP0) / DEG;
                if (fabsf(a) > fabsf(mvPeak)) mvPeak = a;
            }
            if (++tT * DT_MS > 400) { resA = tDth / DEG; resB = mvPeak; resDone = true; mode = IDLE; }
            break;
        }
        default: break;
        }

        // ---- safety ----
        if (running(mode) && mode != SIGNTEST && mode != MOVETEST && fabsf(alpha) > P.arm_limit * DEG) {
            char b[120];
            snprintf(b, sizeof b, "# STOP: arm passed +/-%.0f deg (arm_limit). Bring the arm back: pos 0, then x", P.arm_limit);
            mode = IDLE; post(b);
        }
        if (otaStop && mode != IDLE) mode = IDLE;

        // ---- actuate ----
        axis.lock();
        if (mode == MOTORDIAG) {
            // the console task drives the motor directly ('motor' command)
        } else if (running(mode) && !otaStop) {
            if (!wDirect) {
                u = clampf(u, -P.u_max, P.u_max);
                float wNew = clampf(w + u * DT, -P.w_max, P.w_max);
                pred.push((wNew - w) / DT);
                w = wNew;
            } else pred.push(0);
            axis.setVelocity(w, DT);
            axis.syncNudge(P.sync_tau, DT);
        } else {
            w = 0;
            pred.push(0);
            axis.release();
            axis.snap();
        }
        if (mode != MOTORDIAG) axis.service();
        axis.plan();
        axis.unlock();
        static uint8_t pollDiv = 0;
        if (mode == IDLE && !axis.active() && ++pollDiv >= 50) { pollDiv = 0; gDriver->poll(); }   // 10 Hz, stopped only (UART is slow)

        float stepsNow = axis.stepPosition();
        // ---- recorder ----
        {
            bool recOn = mode == ARMED || mode == BALANCE || mode == SWINGUP;
            bool wasOn = prev == ARMED || prev == BALANCE || prev == SWINGUP;
            if (recOn && !wasOn) { recHead = 0; recCount = 0; runT0 = millis(); stepsAtStart = stepsNow; recSub = 0; }
            if (recOn && ++recSub >= 5) {
                recSub = 0;
                Rec &r = rec[recHead];
                r.t = (uint16_t)(millis() - runT0);
                r.th = (int16_t)(th / DEG * 100);
                r.thd = (int16_t)clampf(thd / DEG * 10, -32000, 32000);
                r.al = (int16_t)clampf(alpha / DEG * 10, -32000, 32000);
                r.sp = (int16_t)clampf((stepsNow - stepsAtStart) / DEG * 10, -32000, 32000);
                r.w = (int16_t)clampf(w / DEG, -32000, 32000);
                r.u = (int16_t)clampf(u, -32000, 32000);
                r.m = mode;
                recHead = (recHead + 1) % REC_N;
                if (recCount < REC_N) recCount++;
            }
            if (wasOn && !recOn) {
                recDump = true;
                if (balMs > 3000) {
                    saveCal = true;
                    char b[120]; snprintf(b, sizeof b, "# balanced %.1f s, upright trim learned: %+.2f deg (saved)", balMs / 1000.0f, trim / DEG);
                    post(b);
                }
            }
            prev = mode;
        }

        // ---- publish ----
        tTheta = th; tAlpha = alpha; tU = u; tW = w; tThd = thd; tSteps = stepsNow;
        Sample &s = ring[ringHead % SN];
        s.ms = millis(); s.th = th / DEG; s.al = alpha / DEG; s.u = u; s.w = w; s.thd = thd / DEG;
        s.steps = stepsNow / DEG; s.mode = mode;
        __sync_synchronize();
        ringHead = ringHead + 1;

        uint32_t lu = micros() - t0;
        tLoopUs = lu;
        if (lu > tLoopMaxUs) tLoopMaxUs = lu;
    }
}

// ============================================================ console side ===
static bool stream = false, liveView = true;
static void pump();
static void webService();

static void request(Mode m) { reqMode = m; modeRequested = true; }

static bool runAndWait(Mode m, uint32_t timeoutMs) {
    resDone = false;
    request(m);
    uint32_t t0 = millis();
    while (!resDone && millis() - t0 < timeoutMs) { pump(); delay(2); }
    return resDone;
}

static void waitMs(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { pump(); delay(2); }
}

static bool abortWiz = false;
static bool waitEnter(const char *prompt) {
    Console::printf("\n>> %s\n   press Enter to continue (x = abort)\n", prompt);
    char line[160];
    for (;;) {
        pump();
        if (Console::readLine(line, sizeof line)) {
            if (line[0] == 'x' || line[0] == 'X') { abortWiz = true; request(IDLE); Console::print("# setup aborted\r\n"); return false; }
            return true;
        }
        delay(5);
    }
}

static void verdict(int n, const char *what, bool ok, const char *detail) {
    Console::printf("[%d] %-28s %s   %s\n", n, what, ok ? "PASS" : "FAIL", detail);
}

static void wizard() {
    abortWiz = false;
    bool was = stream; stream = false;
    char d[180];
    Console::print("\r\n================ GUIDED SETUP ================\r\n");
    Console::print("Keep the arm's sweep area clear. Type x + Enter at any prompt to stop.\r\n");
    request(IDLE); waitMs(50);

    // 1. hardware
    snprintf(d, sizeof d, "%s, %s", gDriver->name(), driverOk ? "answering" : "NOT answering (check motor supply 12-24 V / driver module)");
    verdict(1, "Motor driver", driverOk || gDriver == &gA4988, d);
    if (!encFound) { verdict(2, "AS5600 found", false, "no answer at I2C 0x36"); goto done; }

    // 2. pendulum sensor
    if (!waitEnter("Let the pendulum HANG and hold it completely still (or let it settle)")) goto done;
    magRead = true; waitMs(20);
    {
        uint8_t s = magStatus;
        bool md = s & 0x20, ml = s & 0x10, mh = s & 0x08;
        snprintf(d, sizeof d, "status 0x%02X: %s", s, !md ? "NO MAGNET" : mh ? "too strong (too close)" : ml ? "too weak (too far)" : "magnet OK");
        verdict(2, "AS5600 magnet", md && !ml && !mh, d);
        if (!md) { Console::print("    -> check the magnet in the pendulum cap faces the AS5600 on the SMC board\r\n"); goto done; }
    }
    // 2 s of readings: the slow part (pendulum / arm still moving) and the sensor noise
    // are judged separately. Peak-to-peak over hundreds of samples is not used: the
    // AS5600's step is 0.088 deg, so a normal chip shows 0.5-1 deg p-p over 1000 readings.
    if (!runAndWait(MAGTEST, 4000)) { verdict(3, "AS5600 reading stable", false, "no result"); goto done; }
    {
        MagStats ms = magAnalyse(magBufF);
        bool still = ms.slowPP < 0.5f, quiet = ms.fastRms < 0.12f;
        snprintf(d, sizeof d, "noise %.3f deg rms (limit 0.12), slow movement %.2f deg (limit 0.5), spikes removed %d",
                 ms.fastRms, ms.slowPP, (int)magGlitch);
        verdict(3, "AS5600 reading stable", still && quiet, d);
        if (!still) { Console::print("    -> the pendulum (or the released arm) is still moving: let it settle, rerun 'w'\r\n"); goto done; }
        if (!quiet) { Console::print("    -> the reading is noisy. Type  mag  for a diagnosis\r\n"); goto done; }
    }

    // 3. calibrate hanging
    if (!runAndWait(CALIB, 2000)) { verdict(4, "Calibrate hanging", false, "no result"); goto done; }
    waitMs(30);
    snprintf(d, sizeof d, "theta now %.1f deg (should be +/-180), spread %.2f deg", tTheta / DEG, (float)resA);
    verdict(4, "Calibrate hanging", calibrated && fabsf(fabsf(tTheta / DEG) - 180.0f) < 3.0f && resA < 1.5f, d);
    if (!calibrated || resA >= 1.5f) { Console::print("    -> pendulum moved during calibration. Rerun 'w'\r\n"); goto done; }

    // 4. arm zero
    if (!waitEnter("Turn the ARM by hand to its centre position (cable loop relaxed). Keep the pendulum hanging")) goto done;
    reqZero = true; waitMs(20);
    verdict(5, "Arm zero", true, "arm angle set to 0 here");

    // 5. motor test
    if (!waitEnter("MOTOR TEST: the arm will swing ~30 deg and come back. Keep clear")) goto done;
    if (!runAndWait(MOVETEST, 3000)) { verdict(6, "Motor moves", false, "no result"); goto done; }
    snprintf(d, sizeof d, "step count: peak %+.1f deg (want +30), end %+.1f deg (want 0)", (float)resA, (float)resB);
    {
        bool ok = fabsf(resA - 30.0f) < 6.0f && fabsf(resB) < 4.0f;
        verdict(6, "Motor moves", ok, d);
        if (!ok) Console::print("    -> type  motor  after the setup for a motor / driver diagnosis\r\n");
        if (!waitEnter("Did the ARM physically swing ~30 deg and return? (buzzing without moving = motor current / wiring)")) goto done;
    }

    // 6. sign test (+ automatic flip)
    if (!waitEnter("SIGN TEST: let the pendulum hang still again. The arm twitches once")) goto done;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (!runAndWait(SIGNTEST, 2000)) { verdict(7, "Sign test", false, "no result"); goto done; }
        float dth = resA;
        if (fabsf(dth) < 0.3f) {
            snprintf(d, sizeof d, "pendulum moved only %+.2f deg while the arm kicked %+.1f deg (step count)", dth, (float)resB);
            verdict(7, "Sign test", false, d);
            if (fabsf(resB) > 5.0f)
                Console::print("    -> the arm moved but the pendulum went WITH it: the sensor reads the pendulum relative to the arm,\r\n"
                               "       so the pendulum is being dragged - magnet cap rubbing on the board / AS5600, or a tight pendulum bearing / nut.\r\n"
                               "       Check: flick the pendulum by hand - it should swing freely for many seconds.\r\n");
            else Console::print("    -> the arm did not kick: type  motor  for a diagnosis\r\n");
            goto done;
        }
        if (dth > 0) {
            snprintf(d, sizeof d, "dtheta %+.2f deg, direction %+d", dth, (int)pendDir);
            verdict(7, "Sign test", true, d);
            break;
        }
        pendDir = -pendDir;
        saveCal = true;
        Console::printf("[7] Sign test: direction was wrong (dtheta %+.2f) -> flipped to %+d and saved. Re-checking...\n", dth, (int)pendDir);
        runAndWait(CALIB, 2000);
        waitMs(300);
        if (attempt == 1) { verdict(7, "Sign test", false, "still wrong after flip"); goto done; }
    }

    Console::print("\r\n============ SETUP PASSED ============\r\n");
    Console::print("Calibration is saved and reloads at power-up.\r\n");
    Console::print("Next:  b = catch test (lift the pendulum SLOWLY to upright)   u = swing-up   x = stop\r\n");
done:
    Console::flushPosts();
    stream = was;
}

static MagStats magAnalyse(const uint16_t *magBuf) {
    static float x[MAG_N];
    MagStats r = {0, 0, 0, 0};
    float lo = 1e9, hi = -1e9;
    for (int i = 0; i < MAG_N; i++) {
        int d = (int)magBuf[i] - (int)magBuf[0];
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        x[i] = d * (360.0f / 4096.0f);
        lo = fminf(lo, x[i]); hi = fmaxf(hi, x[i]);
        if (i && fabsf(x[i] - x[i - 1]) > 0.5f) r.jumps++;
    }
    r.pp = hi - lo;
    // 100 ms moving average = the slow part (a swinging pendulum / arm, ~1 Hz);
    // what is left over is sensor noise
    const int W = 50;
    float slo = 1e9, shi = -1e9, sum = 0, sq = 0;
    int n = 0;
    for (int i = W / 2; i < MAG_N - W / 2; i++) {
        float m = 0;
        for (int j = -W / 2; j < W / 2; j++) m += x[i + j];
        m /= W;
        slo = fminf(slo, m); shi = fmaxf(shi, m);
        float e = x[i] - m;
        sum += e; sq += e * e; n++;
    }
    r.slowPP = shi - slo;
    r.fastRms = sqrtf(fmaxf(sq / n - (sum / n) * (sum / n), 0));
    return r;
}

static void magDiagnose() {
    if (mode != IDLE) { Console::print("# stop first (x)\r\n"); return; }
    if (!encFound) { Console::print("# AS5600 not found at I2C 0x36\r\n"); return; }
    Console::print("# magnet diagnosis: leave the pendulum hanging and do not touch the rig (about 5 s)\r\n");
    waitMs(500);
    if (!runAndWait(MAGTEST, 4000)) { Console::print("# no result\r\n"); return; }
    MagStats a = magAnalyse(magBuf), af = magAnalyse(magBufF);
    int gA = magGlitch;
    uint8_t st = magStatus, agc = magAgc;
    uint16_t mg = magMag;
    int errA = magErr;
    // second pass with the WiFi transmitter turned right down (the link stays up)
    wifi_power_t pw = WiFi.getTxPower();
    bool wifiOn = WiFi.getMode() != WIFI_OFF;
    if (wifiOn) WiFi.setTxPower(WIFI_POWER_MINUS_1dBm);
    waitMs(100);
    bool okB = runAndWait(MAGTEST, 4000);
    if (wifiOn) WiFi.setTxPower(pw);
    MagStats b = okB ? magAnalyse(magBuf) : MagStats{0, 0, 0, 0};
    MagStats bf = okB ? magAnalyse(magBufF) : MagStats{0, 0, 0, 0};
    int gB = magGlitch;

    bool md = st & 0x20, ml = st & 0x10, mh = st & 0x08;
    Console::printf("# status 0x%02X: magnet %s%s%s | AGC %u | magnitude %u | CONF hi 0x%02X | I2C errors %d\n",
                    st, md ? "detected" : "NOT detected", ml ? ", TOO WEAK (too far)" : "", mh ? ", TOO STRONG (too close)" : "",
                    agc, mg, magConfHi, errA);
    Console::print("#   AGC: the chip's gain. On 3.3 V it runs 0..128: middle = ideal gap, near 128 = field weak, near 0 = field strong.\r\n");
    Console::print("#   magnitude: field strength the chip sees; a steady few hundred to ~3000 is fine.\r\n");
    Console::printf("#   sensor setting: chip filter %dx, fast filter %s, spike filter %.2f deg\n",
                    (int)P.enc_sf, P.enc_fth > 0 ? "on" : "off", P.enc_glitch);
    Console::print("#                     total p-p   slow movement p-p   sensor noise rms   jumps >0.5 deg   | after spike filter: p-p  (spikes removed)\r\n");
    Console::printf("#   WiFi normal       %6.2f deg      %6.2f deg          %6.3f deg       %3d             |   %5.2f deg  (%d)\n",
                    a.pp, a.slowPP, a.fastRms, a.jumps, af.pp, gA);
    if (okB) Console::printf("#   WiFi TX lowered   %6.2f deg      %6.2f deg          %6.3f deg       %3d             |   %5.2f deg  (%d)\n",
                    b.pp, b.slowPP, b.fastRms, b.jumps, bf.pp, gB);
    Console::print("#   (a good AS5600 here: noise rms < 0.06 deg, no jumps; old breakout arm passed < 0.6 deg p-p)\r\n");

    Console::print("# verdict: ");
    if (!md || ml || mh) Console::print("the magnet is out of range - check the gap and that the magnet is diametrically magnetised.\r\n");
    else if (errA > 5) Console::print("I2C errors during the test - bad contact / pull-ups on the AS5600 lines.\r\n");
    else if (a.jumps > 0 && a.slowPP < 0.3f && a.fastRms < 0.08f)
        Console::printf("background noise is fine, but there are single-sample SPIKES (%d in 2 s). The spike filter %s them "
                        "(p-p %.2f deg after it). If many remain: try  set enc_sf 8  or check the motor cable routing near the chip.\n",
                        a.jumps, P.enc_glitch > 0 ? "removes" : "is OFF and would remove", af.pp);
    else if (a.fastRms < 0.08f && a.slowPP > 0.5f)
        Console::print("the SENSOR IS FINE; something is really MOVING slowly - the pendulum still swinging, or the released arm rocking "
                       "on its cable loop / motor detent. Let it settle longer (or steady the arm by hand) and rerun.\r\n");
    else if (okB && a.fastRms > 0.08f && b.fastRms < 0.6f * a.fastRms)
        Console::print("noise DROPS with the WiFi transmitter turned down -> WiFi radio / supply ripple reaches the AS5600. "
                       "Check the 3.3 V rail (bulk capacitor near the AS5600, supply wiring); tell me and I'll lower the TX power in firmware.\r\n");
    else if (a.fastRms > 0.08f)
        Console::print("real SENSOR NOISE, not caused by WiFi. Usual causes: magnet off-centre or too far (look at AGC), "
                       "the motor cable / driver current passing close to the chip, or a noisy 3.3 V. Rerun once with the motor power unplugged to rule out the driver.\r\n");
    else Console::print("reading looks clean now - rerun 'w'.\r\n");
}

// ---- 'motor': find out why the arm does not move -------------------------------
static bool drvDiag(uint32_t &io, uint32_t &ds, uint8_t &gs, uint16_t &ms) {
    io = ds = 0; gs = 0; ms = 0;
    return gDriver->diag(io, ds, gs, ms);
}

static bool waitStop(FastAccelStepper *s, uint32_t ms) {
    uint32_t t0 = millis();
    while (s->isRunning() && millis() - t0 < ms) { pump(); delay(2); }
    return !s->isRunning();
}

static void motorDiagnose() {
    if (mode != IDLE) { Console::print("# stop first (x)\r\n"); return; }
    FastAccelStepper *s = axis.raw();
    if (!s) { Console::print("# stepper engine not running\r\n"); return; }
    Console::print("# MOTOR DIAGNOSIS - the arm moves ~5 deg, then 30 deg out and back. Keep clear.\r\n");
    request(MOTORDIAG);
    waitMs(30);
    if (mode != MOTORDIAG) { Console::print("# could not enter the test mode\r\n"); return; }

    const int ms16 = (int)P.microsteps;
    const float spd = 200.0f * ms16 / 360.0f;           // steps per degree
    uint32_t io0, io1, ds, ioX, dsX; uint8_t gs, gsX; uint16_t mc0, mc1;
    bool tmc;

    // 1) enable line: what the driver itself sees on its EN pin
    axis.lock(); s->disableOutputs(); axis.unlock(); waitMs(50);
    tmc = drvDiag(io0, ds, gs, mc0);
    axis.lock(); s->enableOutputs(); axis.unlock(); waitMs(300);
    drvDiag(io1, ds, gs, mc0);
    if (tmc) {
        Console::printf("# [1] EN pin at the driver: outputs OFF -> %s, outputs ON -> %s   (want: disabled, then enabled)\n",
                        (io0 & 1) ? "disabled" : "ENABLED", (io1 & 1) ? "DISABLED" : "enabled");
        Console::printf("# [2] driver status 0x%08lX: %s%s%s%s%s%s | coil current scale %lu/31 | GSTAT 0x%02X%s%s%s\n",
                        (unsigned long)ds,
                        (ds & (1ul << 31)) ? "standstill " : "",
                        (ds & ((1ul << 2) | (1ul << 3))) ? "SHORT-TO-GND " : "",
                        (ds & ((1ul << 4) | (1ul << 5))) ? "SHORT-TO-SUPPLY " : "",
                        (ds & ((1ul << 6) | (1ul << 7))) ? "open-load-flag(only valid while moving) " : "",
                        (ds & 2) ? "OVERTEMP " : (ds & 1) ? "overtemp-warning " : "",
                        (ds & (1ul << 30)) ? "stealthChop" : "spreadCycle",
                        (unsigned long)((ds >> 16) & 31), gs,
                        (gs & 1) ? " reset" : "", (gs & 2) ? " DRIVER-ERROR" : "", (gs & 4) ? " CHARGE-PUMP-UNDERVOLTAGE (motor supply low/off?)" : "");
    } else {
        Console::printf("# [1-2] %s: no register read-back for this driver type\n", gDriver->name());
    }

    // 2) small position move: 3 full steps (5.4 deg); the driver's own microstep counter
    //    proves whether the STEP pulses arrive
    int32_t p0 = s->getCurrentPosition();
    axis.lock();
    s->setSpeedInHz((uint32_t)(20 * spd));
    s->setAcceleration((int32_t)(200 * spd));
    s->move(3 * ms16);
    axis.unlock();
    waitStop(s, 2000); waitMs(150);
    int32_t p1 = s->getCurrentPosition();
    bool tmc2 = drvDiag(ioX, dsX, gsX, mc1);
    int dmc = ((int)mc1 - (int)mc0) & 1023;
    if (dmc > 512) dmc -= 1024;
    Console::printf("# [3] 3-full-step move: step pulses sent %ld (want %d)", (long)(p1 - p0), 3 * ms16);
    bool cntOk = abs(abs(dmc) - 256) <= 16;    // 768 counts forward reads as -256, backward as +256 (counter wraps at 1024)
    if (tmc && tmc2) Console::printf(", driver step counter %s (raw %+d)\n", cntOk ? "matches 3 full steps" : "DOES NOT match", dmc); else Console::print("\r\n");
    axis.lock();
    s->move(-(p1 - p0));
    axis.unlock();
    waitStop(s, 2000); waitMs(150);

    // 3) the velocity commands, exactly like the stock firmware (speed + apply + run every 2 ms)
    int32_t p2 = s->getCurrentPosition();
    axis.lock();
    s->setAcceleration((int32_t)lroundf(P.accel_dps2 * spd));
    axis.unlock();
    uint32_t t0 = millis(); int calls = 0;
    while (millis() - t0 < 1000) {
        axis.lock();
        s->setSpeedInMilliHz((uint32_t)lroundf(30.0f * spd * 1000.0f));
        s->applySpeedAcceleration();
        s->runForward();
        axis.unlock();
        calls++;
        delay(2);
        if ((calls & 15) == 0) pump();
    }
    axis.lock(); s->stopMove(); axis.unlock(); waitStop(s, 1000); waitMs(100);
    int32_t p3 = s->getCurrentPosition();
    Console::printf("# [4] 30 deg/s for 1 s (%d speed updates): moved %.1f deg by step count (want 30)\n", calls, (p3 - p2) / spd);
    t0 = millis();
    while (millis() - t0 < 1000) {
        axis.lock();
        s->setSpeedInMilliHz((uint32_t)lroundf(30.0f * spd * 1000.0f));
        s->applySpeedAcceleration();
        s->runBackward();
        axis.unlock();
        delay(2);
        if ((millis() & 31) == 0) pump();
    }
    axis.lock(); s->stopMove(); axis.unlock(); waitStop(s, 1000); waitMs(100);
    int32_t p4 = s->getCurrentPosition();
    Console::printf("# [5] and back: %.1f deg (want -30)\n", (p4 - p3) / spd);

    // restore: the control task re-applies speed / accel / current settings
    axis.forgetMotion();
    Params::changedFlags |= PF_MOTOR;
    request(IDLE);
    waitMs(30);

    // verdict
    Console::print("# verdict: ");
    long sent = p1 - p0;
    if (tmc && (io1 & 1)) Console::print("the driver stays DISABLED: the EN line does not reach the TMC2209 (EN pin / solder / jumper).\r\n");
    else if (tmc && (gs & 4)) Console::print("charge-pump undervoltage: the motor supply (12-24 V) is off or too low.\r\n");
    else if (tmc && (ds & 0x3C)) Console::print("short circuit flagged on a coil output: check the motor cable / connector.\r\n");
    else if (sent != 3 * ms16) Console::print("the step generator did not send the requested pulses - firmware problem, send me this output.\r\n");
    else if (tmc && tmc2 && !cntOk)
        Console::print("pulses are sent but the driver does not count them: the STEP (or DIR) line does not reach the driver.\r\n");
    else if (fabsf((p3 - p2) / spd - 30.0f) > 3.0f)
        Console::print("position moves work but velocity mode does not - firmware problem, send me this output.\r\n");
    else Console::print("electrically everything works. If the arm still did not turn: motor coils wired wrongly (only one coil per pair),"
                        " current too low for the heavier arm (try  set current_ma 1500), or something is jammed.\r\n");
    Console::print("# Tell me also what you SAW: did the arm move in [3] (~5 deg) and [4]/[5] (30 deg out and back)?\r\n");
}

// ---- 'pos': move the arm to an angle (positioning mode, for checking the motor) ----
static bool posMoving = false;
static void posCommand(const char *args) {
    float deg = 0, spd = 45;
    int n = sscanf(args, "%f %f", &deg, &spd);
    if (n < 1) {
        Console::printf("# usage: pos <deg> [deg/s]   e.g. pos 90, pos -90, pos 0   (arm now at %.1f deg by step count; x = release)\n",
                        axis.stepPosition() / DEG);
        return;
    }
    if (mode != IDLE && mode != MOTORDIAG) { Console::print("# stop first (x)\r\n"); return; }
    float lim = P.arm_limit;
    if (deg > lim || deg < -lim) { Console::printf("# limited to +/-%.0f deg (arm_limit, cable)\n", lim); deg = deg > 0 ? lim : -lim; }
    spd = clampf(spd, 5, 360);
    FastAccelStepper *s = axis.raw();
    if (!s) return;
    if (mode == IDLE) {
        request(MOTORDIAG);
        waitMs(30);
        if (mode != MOTORDIAG) { Console::print("# could not enter positioning mode\r\n"); return; }
        axis.lock(); s->enableOutputs(); axis.unlock();
        waitMs(50);
    }
    float stepsPerDeg = axis.stepsPerRad() * DEG;
    axis.lock();
    s->setSpeedInHz((uint32_t)lroundf(spd * stepsPerDeg));
    s->setAcceleration((int32_t)lroundf(4.0f * spd * stepsPerDeg));     // reaches the speed in 0.25 s
    int32_t delta = (int32_t)lroundf((deg * DEG - axis.stepPosition()) * axis.stepsPerRad());
    s->move(delta);
    axis.unlock();
    posMoving = true;
    Console::printf("# arm -> %+.1f deg at %.0f deg/s (%+ld steps). Motor holds there until x.\n", deg, spd, (long)delta);
}
static void posPump() {
    if (!posMoving || mode != MOTORDIAG) { posMoving = false; return; }
    FastAccelStepper *s = axis.raw();
    if (s && !s->isRunning()) {
        posMoving = false;
        Console::printf("# arm at %+.1f deg by step count. Compare with the real arm (pendulum sensor shows %.1f deg)\n",
                        axis.stepPosition() / DEG, tTheta / DEG);
    }
}
static void leaveMotorMode() {
    if (mode != MOTORDIAG) return;
    FastAccelStepper *s = axis.raw();
    if (s) { axis.lock(); s->stopMove(); axis.unlock(); waitStop(s, 1500); }
    posMoving = false;
    axis.forgetMotion();
    Params::changedFlags |= PF_MOTOR;
}

// LQR gains (same weights as v1) for an arm that pushes the pendulum with a given
// strength relative to the model: strength, k0..k3, kc0..kc3
static const float STRENGTH_TABLE[][9] = {
    {0.40f, -12.6241f, -9.9783f, -726.8564f, -101.1658f, -25.1472f, -17.6936f, -1005.8250f, -139.9867f},
    {0.45f, -12.6241f, -9.9905f, -647.5472f, -90.1296f, -25.1472f, -17.7039f, -895.1513f, -124.5853f},
    {0.50f, -12.6241f, -10.0041f, -584.2458f, -81.3213f, -25.1472f, -17.7154f, -806.7240f, -112.2798f},
    {0.55f, -12.6241f, -10.0191f, -532.5841f, -74.1328f, -25.1472f, -17.7280f, -734.4749f, -102.2259f},
    {0.60f, -12.6241f, -10.0353f, -489.6500f, -68.1589f, -25.1472f, -17.7417f, -674.3585f, -93.8604f},
    {0.65f, -12.6241f, -10.0528f, -453.4274f, -63.1190f, -25.1472f, -17.7566f, -623.5740f, -86.7936f},
    {0.70f, -12.6241f, -10.0715f, -422.4759f, -58.8127f, -25.1472f, -17.7726f, -580.1209f, -80.7472f},
    {0.75f, -12.6241f, -10.0914f, -395.7392f, -55.0929f, -25.1472f, -17.7897f, -542.5318f, -75.5168f},
    {0.80f, -12.6241f, -10.1124f, -372.4251f, -51.8495f, -25.1472f, -17.8078f, -509.7064f, -70.9494f},
    {0.85f, -12.6241f, -10.1346f, -351.9277f, -48.9980f, -25.1472f, -17.8270f, -480.8032f, -66.9278f},
    {0.90f, -12.6241f, -10.1578f, -333.7756f, -46.4729f, -25.1472f, -17.8473f, -455.1676f, -63.3610f},
    {0.95f, -12.6241f, -10.1821f, -317.5969f, -44.2224f, -25.1472f, -17.8685f, -432.2828f, -60.1769f},
    {1.00f, -12.6241f, -10.2074f, -303.0937f, -42.2051f, -25.1472f, -17.8908f, -411.7353f, -57.3182f},
    {1.05f, -12.6241f, -10.2337f, -290.0251f, -40.3874f, -25.1472f, -17.9140f, -393.1904f, -54.7382f},
    {1.10f, -12.6241f, -10.2608f, -278.1938f, -38.7420f, -25.1472f, -17.9382f, -376.3743f, -52.3987f},
    {1.15f, -12.6241f, -10.2889f, -267.4371f, -37.2460f, -25.1472f, -17.9633f, -361.0607f, -50.2683f},
    {1.20f, -12.6241f, -10.3178f, -257.6192f, -35.8807f, -25.1472f, -17.9893f, -347.0609f, -48.3208f},
};
static float lagLastDelay = -1, lagLastStrength = -1;

static void gainsFor(float strength, float *g) {
    const int N = sizeof(STRENGTH_TABLE) / sizeof(STRENGTH_TABLE[0]);
    strength = clampf(strength, STRENGTH_TABLE[0][0], STRENGTH_TABLE[N - 1][0]);
    int i = 0;
    while (i < N - 2 && STRENGTH_TABLE[i + 1][0] < strength) i++;
    float f = (strength - STRENGTH_TABLE[i][0]) / (STRENGTH_TABLE[i + 1][0] - STRENGTH_TABLE[i][0]);
    for (int j = 0; j < 8; j++) g[j] = STRENGTH_TABLE[i][j + 1] + f * (STRENGTH_TABLE[i + 1][j + 1] - STRENGTH_TABLE[i][j + 1]);
}

static void lagApply() {
    if (lagLastDelay < 0) { Console::print("# run  lag  first\r\n"); return; }
    float g[8];
    gainsFor(lagLastStrength, g);
    const char *names[8] = {"k0", "k1", "k2", "k3", "kc0", "kc1", "kc2", "kc3"};
    for (int j = 0; j < 8; j++) Params::set(names[j], g[j], true);
    Params::set("delay_ms", roundf(lagLastDelay), true);
    Params::set("arm_eff", lagLastStrength, true);
    Console::printf("# applied: delay_ms %.0f, arm_eff %.2f, k = %.2f %.2f %.1f %.2f, kc = %.2f %.2f %.1f %.2f\n",
                    P.delay_ms, P.arm_eff, P.k[0], P.k[1], P.k[2], P.k[3], P.kc[0], P.kc[1], P.kc[2], P.kc[3]);
    Console::print("# try  b  (or  u ). If it balances: save\r\n");
}

// ---- 'lag': measure arm -> pendulum delay and strength --------------------------
static void smooth(const float *in, float *out, int n, int h) {
    for (int i = 0; i < n; i++) {
        float s = 0; int c = 0;
        for (int j = i - h; j <= i + h; j++) if (j >= 0 && j < n) { s += in[j]; c++; }
        out[i] = s / c;
    }
}
// fits  phi'' + a*phi = c * x(t - D)  for D = 0..100 ms; returns best D [ms], c, R^2
static void lagFit(const float *phidd, const float *phi, const float *x, int n, float a,
                   float &bestD, float &bestC, float &bestR2) {
    bestR2 = -1e9; bestD = 0; bestC = 0;
    for (int D = 0; D <= 50; D++) {
        double sxy = 0, sxx = 0, syy = 0, sy = 0; int m = 0;
        for (int i = 20 + D; i < n - 20; i++) {
            double y = phidd[i] + a * phi[i], xv = x[i - D];
            sxy += xv * y; sxx += xv * xv; syy += y * y; sy += y; m++;
        }
        if (sxx <= 0 || m < 10) continue;
        double c = sxy / sxx;
        double res = syy - c * sxy, tot = syy - sy * sy / m;
        double r2 = tot > 0 ? 1 - res / tot : 0;
        if (r2 > bestR2) { bestR2 = r2; bestD = D * DT * 1000; bestC = c; }
    }
}
static void lagTest() {
    if (mode != IDLE) { Console::print("# stop first (x)\r\n"); return; }
    if (!encFound) { Console::print("# AS5600 not found\r\n"); return; }
    Console::print("# LAG TEST: let the pendulum hang still. The arm shakes 2x (0..30 deg) - keep clear (about 2 s)\r\n");
    waitMs(300);
    if (!runAndWait(LAGTEST, 4000)) { Console::print("# no result\r\n"); return; }
    static float phi[LAG_N], phidd[LAG_N], st[LAG_N], acc[LAG_N], tmp[LAG_N];
    const int n = LAG_N;
    // hanging: phi = theta measured from its rest value; a = g / Le
    smooth(lagTh, phi, n, 4);
    for (int i = 1; i < n - 1; i++) phidd[i] = (phi[i + 1] - 2 * phi[i] + phi[i - 1]) / (DT * DT);
    phidd[0] = phidd[n - 1] = 0;
    smooth(phidd, tmp, n, 4); memcpy(phidd, tmp, sizeof tmp);
    smooth(lagSt, st, n, 4);
    for (int i = 1; i < n - 1; i++) acc[i] = (st[i + 1] - 2 * st[i] + st[i - 1]) / (DT * DT);
    acc[0] = acc[n - 1] = 0;
    smooth(acc, tmp, n, 4); memcpy(acc, tmp, sizeof tmp);
    static float uS[LAG_N];
    smooth(lagU, uS, n, 4);
    float a = 9.81f / P.pend_le;
    float model = P.arm_r / P.pend_le;
    float dT, cT, rT, dM, cM, rM;
    lagFit(phidd, phi, uS, n, a, dT, cT, rT);    // command -> pendulum (everything)
    lagFit(phidd, phi, acc, n, a, dM, cM, rM);   // executed steps -> pendulum (mechanics only)
    float swing = 0;
    for (int i = 0; i < n; i++) swing = fmaxf(swing, fabsf(lagTh[i]));
    Console::printf("# pendulum swung up to %.1f deg (from rest)\n", swing / DEG);
    (void)dM; (void)cM; (void)rM;
    Console::printf("# command -> pendulum : delay %3.0f ms, strength %3.0f%% of the model (fit %.2f)\n", dT, 100 * fabsf(cT) / model, rT);
    if (rT < 0.5f || swing < 3 * DEG) {
        Console::print("# the fit is poor - was the pendulum hanging still? Repeat 'lag'.\r\n");
        return;
    }
    lagLastDelay = dT; lagLastStrength = clampf(fabsf(cT) / model, 0.4f, 1.2f);
    Console::printf("# -> suggested: delay_ms %.0f (now %.0f), arm_eff %.2f (now %.2f) and matching gains. Type  lag apply  to use them.\n",
                    dT, P.delay_ms, lagLastStrength, P.arm_eff);
    if (fabsf(cT) / model < 0.75f)
        Console::print("# the arm pushes the pendulum weakly: check the arm hub set screw on the motor D-flat,\r\n"
                       "#    play between arm and shaft, the pendulum bearing, and try more motor current.\r\n");
}

// ---- 'driver': which motor driver module is fitted (saved, shared with the stock firmware)
static const char *DRV_NAMES[] = {"tmc2209", "tmc5160", "a4988"};
static void driverCommand(const char *args) {
    char want[16] = {0};
    sscanf(args, "%15s", want);
    SmcConfig cfg;
    ConfigStore::load(cfg);
    int cur = cfg.driver_type <= SMC_DRV_A4988 ? cfg.driver_type : 0;
    if (!want[0]) {
        Console::printf("# driver: %s in use (%s), saved setting: %s.  Change: driver tmc2209 | tmc5160 | a4988\n",
                        gDriver->name(), driverOk ? "answering" : "not answering", DRV_NAMES[cur]);
        return;
    }
    int sel = -1;
    for (int i = 0; i < 3; i++) if (!strcasecmp(want, DRV_NAMES[i])) sel = i;
    if (sel < 0 && want[0] >= '0' && want[0] <= '2' && !want[1]) sel = want[0] - '0';
    if (sel < 0) { Console::print("# unknown driver - use tmc2209, tmc5160 or a4988\r\n"); return; }
    if (mode != IDLE) { request(IDLE); waitMs(50); }      // changing the driver stops the motor
    if (sel == cur && gDriver == (sel == 1 ? (DriverBase *)&gTmc5160 : sel == 2 ? (DriverBase *)&gA4988 : (DriverBase *)&gTmc2209)) {
        Console::printf("# driver is already %s\n", DRV_NAMES[sel]);
        return;
    }
    cfg.driver_type = (uint8_t)sel;
    if (!ConfigStore::save(cfg)) { Console::print("# saving the driver setting FAILED\r\n"); return; }
    Console::printf("# driver set to %s and saved (the stock SMC firmware uses the same setting).\n", DRV_NAMES[sel]);
    if (sel == SMC_DRV_A4988) Console::print("# A4988: set the motor current with the potentiometer on the driver - current_ma is ignored.\r\n");
    Console::print("# rebooting in 1 s to load it ...\r\n");
    Console::flushPosts();
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) { Net::service(); delay(10); }
    ESP.restart();
}

static void loadCal() {
    Preferences p;
    if (p.begin("furuta", true)) {
        if (p.getBool("cal", false)) {
            rawDown = p.getFloat("down", 0);
            trim = p.getFloat("trim", 0);
            pendDir = p.getFloat("dir", 1);
            calibrated = true;
        }
        p.end();
    }
}

static void storeCal() {
    Preferences p;
    if (p.begin("furuta", false)) {
        p.putFloat("down", rawDown);
        p.putFloat("dir", pendDir);
        p.putBool("cal", calibrated);
        p.putFloat("trim", trim);
        p.end();
    }
}

static void printStatus() {
    char net[200];
    Net::status(net, sizeof net);
    Console::printf("# %s | mode=%s cal=%d dir=%+d trim=%+.2fdeg theta=%.1f alpha=%.1f (steps %.1f) delay=%.0fms\n",
                    furutaVersionTag(), MODE_NAME[mode], (int)calibrated, (int)pendDir, trim / DEG, tTheta / DEG,
                    tAlpha / DEG, tSteps / DEG, pred.delayMs());
    Console::printf("# loop %u us (max %u), late ticks %u, I2C errors %u | driver %s %s, flags 0x%02X | uptime %lu s\n",
                    (unsigned)tLoopUs, (unsigned)tLoopMaxUs, (unsigned)tLate, (unsigned)i2cErrTotal, gDriver->name(),
                    gDriver->comOk() ? "OK" : "NO COMMS", gDriver->readFlags(), (unsigned long)(millis() / 1000));
    Console::printf("# pendulum sensor: spikes removed since boot %u (filter %.2f deg, chip filter %dx)\n",
                    (unsigned)glitchTotal, P.enc_glitch, (int)P.enc_sf);
    Console::printf("# %s\n", net);
    tLoopMaxUs = 0;
}

static void printHelp() {
    Console::print(
        "# ---- run ----\r\n"
        "#  w            guided setup (sensor, calibration, arm zero, motor test, sign test)\r\n"
        "#  b            catch: lift the pendulum by hand, it takes over near upright\r\n"
        "#  u            swing-up from hanging, then balance\r\n"
        "#  x            stop (motor released)           p  status\r\n"
        "#  a <deg> [deg/s]  move the arm to an angle while balancing;  j <deg> [deg/s]  jog by\r\n"
        "#  lag          measure arm->pendulum delay and strength (pendulum hanging);  lag apply  sets delay + gains\r\n"
        "#  pos <deg> [deg/s]  move the arm to an angle (positioning, check the motor); x = release\r\n"
        "#  motor        motor / driver diagnosis (enable line, driver status, step pulses, velocity mode)\r\n"
        "#  mag          magnet / pendulum-sensor diagnosis (noise, field strength, WiFi influence)\r\n"
        "#  c calibrate hanging | z zero arm here | t sign test | m motor test | o <deg> upright trim\r\n"
        "# ---- data ----\r\n"
        "#  r            text stream on/off  theta,alpha,u,w,step_diff,mode  (USB/WiFi console)\r\n"
        "#  live         10 Hz status lines during a run on/off\r\n"
        "#  rec          print the last run's 4 s record again\r\n"
        "#  WiFi data: send \"sub\" to UDP port 4210 (furuta_plotter.py does this)\r\n"
        "# ---- tuning (live, 'save' keeps them) ----\r\n"
        "#  params [prefix]   list        set <name> <value>   change      get <name>\r\n"
        "#  save              store       defaults             factory values (then save)\r\n"
        "#  shortcuts: k <k0> <k1> <k2> <k3> | d <delay_ms> | f <lpf Hz> | n <notch Hz> [Q] | su <A> [EREF] [KA] [KAD] | sp <deg/s>\r\n"
        "# ---- WiFi / system ----\r\n"
        "#  wifi              status      wifi <ssid> <password>   join a network (saved)\r\n"
        "#  ap                start the board's own access point     reboot\r\n"
        "#  driver            show the motor driver   driver tmc2209 | tmc5160 | a4988   change it (saved, reboots)\r\n");
}

static void printParams(const char *prefix) {
    size_t pl = prefix ? strlen(prefix) : 0;
    for (int i = 0; i < Params::count(); i++) {
        const ParamDef &d = Params::at(i);
        if (pl && strncasecmp(d.name, prefix, pl) != 0) continue;
        Console::printf("  %-13s %12.5g   %s%s\n", d.name, *d.v, d.help, (d.flags & PF_IDLE) ? " [stopped only]" : "");
        if ((i & 7) == 7) pump();
    }
}

static void doSet(const char *name, float v) {
    const char *err = Params::set(name, v, mode == IDLE);
    if (err[0]) Console::printf("# %s: %s\n", name, err);
    else Console::printf("# %s = %g\n", Params::find(name)->name, *Params::find(name)->v);
}

static void dumpRecord() {
    int n = recCount, start = (recHead - n + REC_N) % REC_N;
    if (n == 0) { Console::print("# no record yet\r\n"); return; }
    Console::printf("\n# ---- RECORD of the last %.1f s (100 Hz). Copy from here to END RECORD ----\n", n / 100.0f);
    Console::print("t_ms,mode,pend_deg,pend_rate_dps,arm_cmd_deg,arm_steps_deg,arm_speed_dps,accel_cmd_rad_s2\r\n");
    for (int i = 0; i < n; i++) {
        const Rec &r = rec[(start + i) % REC_N];
        Console::printf("%u,%s,%.2f,%.1f,%.1f,%.1f,%d,%d\n", r.t, MODE_NAME[r.m], r.th / 100.0f, r.thd / 10.0f,
                        r.al / 10.0f, r.sp / 10.0f, r.w, r.u);
        if ((i & 15) == 15) { Net::service(); delay(2); }
    }
    Console::printf("# ---- END RECORD (delay comp %.0f ms, dir %+d) ----\n\n", pred.delayMs(), (int)pendDir);
}

// split "wifi <ssid> <password>", ssid may be in quotes
static bool parseWifi(const char *s, char *ssid, size_t sn, char *pass, size_t pn) {
    while (*s == ' ') s++;
    size_t i = 0;
    if (*s == '"') {
        s++;
        while (*s && *s != '"' && i < sn - 1) ssid[i++] = *s++;
        if (*s == '"') s++;
    } else {
        while (*s && *s != ' ' && i < sn - 1) ssid[i++] = *s++;
    }
    ssid[i] = 0;
    while (*s == ' ') s++;
    strncpy(pass, s, pn - 1);
    pass[pn - 1] = 0;
    return ssid[0] != 0;
}

static void command(char *line) {
    while (*line == ' ') line++;
    size_t L = strlen(line);
    while (L && line[L - 1] == ' ') line[--L] = 0;
    if (!L) return;
    // 3D-printer software (Cura, Pronterface, OctoPrint ...) probes every COM port
    // with G-code such as "M105" / "M110 N0". Not for us: ignore it quietly.
    if ((line[0] == 'M' || line[0] == 'G' || line[0] == 'N') && isdigit((unsigned char)line[1])) return;
    char cmd[16] = {0};
    sscanf(line, "%15s", cmd);
    const char *args = line + strlen(cmd);
    // any other command ends 'pos' positioning first (motor stays powered until then)
    if (mode == MOTORDIAG && strcmp(cmd, "pos") && strcmp(cmd, "p") && strcmp(cmd, "x")) {
        leaveMotorMode(); request(IDLE); waitMs(20);
    }
    bool idle = mode == IDLE;

    if (!strcmp(cmd, "x")) { leaveMotorMode(); request(IDLE); Console::print("# stopped\r\n"); }
    else if (!strcmp(cmd, "help") || !strcmp(cmd, "h") || !strcmp(cmd, "?")) printHelp();
    else if (!strcmp(cmd, "w")) wizard();
    else if ((!strcmp(cmd, "b") || !strcmp(cmd, "u")) && mode == IDLE && fabsf(axis.stepPosition()) > 45 * DEG)
        Console::printf("# the arm is at %+.0f deg - bring it back first:  pos 0  then  x  (z only if you centred it by hand)\n",
                        axis.stepPosition() / DEG);
    else if (!strcmp(cmd, "b")) { request(ARMED); Console::print("# ARMED: lift the pendulum SLOWLY to upright and LET GO the moment you see \"caught\" (x = stop)\r\n"); }
    else if (!strcmp(cmd, "u")) { request(SWINGUP); Console::print("# SWING-UP started (x = stop)\r\n"); }
    else if (!strcmp(cmd, "p")) printStatus();
    else if (!strcmp(cmd, "r")) { stream = !stream; Console::printf("# text stream %s (theta_deg,alpha_deg,u,w,step_diff_deg,mode)\n", stream ? "ON" : "OFF"); }
    else if (!strcmp(cmd, "live")) { liveView = !liveView; Console::printf("# live status lines %s\n", liveView ? "ON" : "OFF"); }
    else if (!strcmp(cmd, "rec")) dumpRecord();
    else if (!strcmp(cmd, "mag")) magDiagnose();
    else if (!strcmp(cmd, "motor")) motorDiagnose();
    else if (!strcmp(cmd, "pos")) posCommand(args);
    else if (!strcmp(cmd, "driver")) driverCommand(args);
    else if (!strcmp(cmd, "lag")) {
        char sub[12] = {0}; sscanf(args, "%11s", sub);
        if (!strcmp(sub, "apply")) { if (!idle) Console::print("# stop first (x)\r\n"); else lagApply(); }
        else lagTest();
    }
    else if (!strcmp(cmd, "c")) {
        if (!idle) Console::print("# stop first (x)\r\n");
        else if (runAndWait(CALIB, 2000))
            Console::printf("# calibrate: %s (spread %.2f deg, theta %.1f)\n", resA < 1.5f ? "PASS" : "FAIL - pendulum moved", (float)resA, tTheta / DEG);
    }
    else if (!strcmp(cmd, "z")) { if (!idle) Console::print("# stop first (x)\r\n"); else { reqZero = true; Console::print("# arm zeroed here\r\n"); } }
    else if (!strcmp(cmd, "t")) {
        if (!idle) Console::print("# stop first (x)\r\n");
        else if (runAndWait(SIGNTEST, 2000))
            Console::printf("# sign test: dtheta %+.2f deg (arm kick %+.1f deg) -> %s\n", (float)resA, (float)resB,
                            fabsf(resA) < 0.3f ? "pendulum did not react" : resA > 0 ? "PASS" : "WRONG: run 'w' to fix it automatically");
    }
    else if (!strcmp(cmd, "m")) {
        if (!idle) Console::print("# stop first (x)\r\n");
        else if (runAndWait(MOVETEST, 3000)) Console::printf("# motor test: peak %+.1f deg (want +30), end %+.1f deg\n", (float)resA, (float)resB);
    }
    else if (!strcmp(cmd, "o")) {
        float tdeg = 0;
        if (sscanf(args, "%f", &tdeg) == 1) { trim = tdeg * DEG; saveCal = true; }
        Console::printf("# upright trim %+.2f deg\n", trim / DEG);
    }
    else if (!strcmp(cmd, "a") || !strcmp(cmd, "j")) {
        float d = 0, v = 0;
        int n = sscanf(args, "%f %f", &d, &v);
        if (n < 1) Console::print("# usage: a <deg> [deg/s]   or   j <deg> [deg/s]   (while balancing)\r\n");
        else if (mode != BALANCE) Console::print("# a / j work while balancing - catch first with b or u\r\n");
        else {
            tgtSpeed = n >= 2 ? clampf(v, 5.0f, P.move_speed_max) : P.move_speed;
            tgtDeg = d; tgtRel = (cmd[0] == 'j'); tgtNew = true;
            Console::printf("# arm %s %+.0f deg at %.0f deg/s\n", cmd[0] == 'j' ? "jog" : "to", d, (float)tgtSpeed);
        }
    }
    // ---- parameters ----
    else if (!strcmp(cmd, "params")) { char pre[16] = {0}; sscanf(args, "%15s", pre); printParams(pre[0] ? pre : nullptr); }
    else if (!strcmp(cmd, "set")) {
        char name[24] = {0}; float v;
        if (sscanf(args, "%23s %f", name, &v) == 2) doSet(name, v);
        else Console::print("# usage: set <name> <value>   (params = list)\r\n");
    }
    else if (!strcmp(cmd, "get")) {
        char name[24] = {0};
        sscanf(args, "%23s", name);
        const ParamDef *d = Params::find(name);
        if (d) Console::printf("# %s = %g   (default %g, range %g..%g) %s\n", d->name, *d->v, d->def, d->lo, d->hi, d->help);
        else Console::print("# unknown parameter\r\n");
    }
    else if (!strcmp(cmd, "save")) {
        if (!idle) Console::print("# stop first (x): writing flash pauses the CPU for a moment\r\n");
        else Console::print(Params::save() ? "# parameters saved\r\n" : "# save FAILED\r\n");
    }
    else if (!strcmp(cmd, "defaults")) {
        if (!idle) Console::print("# stop first (x)\r\n");
        else { Params::loadDefaults(); Console::print("# factory parameters loaded (not saved yet: 'save' to keep them)\r\n"); }
    }
    // v1 shortcuts
    else if (!strcmp(cmd, "k")) {
        float k[4];
        if (sscanf(args, "%f %f %f %f", &k[0], &k[1], &k[2], &k[3]) == 4) { doSet("k0", k[0]); doSet("k1", k[1]); doSet("k2", k[2]); doSet("k3", k[3]); }
        else Console::printf("# K = %.4f %.4f %.4f %.4f  (k <k0> <k1> <k2> <k3>)\n", P.k[0], P.k[1], P.k[2], P.k[3]);
    }
    else if (!strcmp(cmd, "d")) { float v; if (sscanf(args, "%f", &v) == 1) doSet("delay_ms", v); else Console::printf("# delay_ms = %g\n", P.delay_ms); }
    else if (!strcmp(cmd, "f")) { float v; if (sscanf(args, "%f", &v) == 1) doSet("thd_lpf_hz", v); else Console::printf("# thd_lpf_hz = %g\n", P.thd_lpf_hz); }
    else if (!strcmp(cmd, "n")) {
        float hz, q; int n = sscanf(args, "%f %f", &hz, &q);
        if (n >= 1) doSet("notch_hz", hz);
        if (n >= 2) doSet("notch_q", q);
        if (n < 1) Console::printf("# notch_hz = %g, notch_q = %g  (n <Hz> [Q], n 0 = off)\n", P.notch_hz, P.notch_q);
    }
    else if (!strcmp(cmd, "su")) {
        float v[4]; int n = sscanf(args, "%f %f %f %f", &v[0], &v[1], &v[2], &v[3]);
        const char *names[4] = {"su_a", "su_eref", "su_ka", "su_kad"};
        for (int i = 0; i < n; i++) doSet(names[i], v[i]);
        Console::printf("# swing-up: A=%g EREF=%g KA=%g KAD=%g  (su <A> [EREF] [KA] [KAD])\n", P.su_a, P.su_eref, P.su_ka, P.su_kad);
    }
    else if (!strcmp(cmd, "sp")) { float v; if (sscanf(args, "%f", &v) == 1) doSet("spread_dps", v); else Console::printf("# spread_dps = %g\n", P.spread_dps); }
    else if (!strcmp(cmd, "s")) { Params::changedFlags |= PF_MOTOR; Console::print("# motor settings re-applied\r\n"); }
    // ---- WiFi / system ----
    else if (!strcmp(cmd, "wifi")) {
        char ssid[40], pass[70];
        if (parseWifi(args, ssid, sizeof ssid, pass, sizeof pass)) {
            Console::printf("# joining \"%s\" (saved; the stock SMC firmware uses the same setting) ...\n", ssid);
            if (!Net::setCredentials(ssid, pass)) Console::print("# ssid max 32, password max 63 characters\r\n");
        } else { char st[200]; Net::status(st, sizeof st); Console::printf("# %s\n", st); }
    }
    else if (!strcmp(cmd, "ap")) Net::startAP();
    else if (!strcmp(cmd, "reboot")) {
        if (!idle) Console::print("# stop first (x)\r\n");
        else { Console::print("# rebooting ...\r\n"); delay(200); ESP.restart(); }
    }
    else Console::printf("# unknown command '%s' - type help\n", cmd);
}

// telemetry + housekeeping, called from the console task (also while the wizard waits)
static void pump() {
    static uint32_t tail = 0, accU = 0, accS = 0, lastUdp = 0, lastLive = 0;
    static char ubuf[1400];
    static size_t ulen = 0;

    Net::service();
    webService();
    Console::flushPosts();

    if (saveCal && mode == IDLE) { saveCal = false; storeCal(); }
    if (otaStop && !Net::otaActive()) otaStop = false;

    uint32_t head = ringHead;
    if (head - tail > SN - 16) tail = head - (SN - 16);       // fell behind: skip ahead
    bool sub = Net::subscribed();
    uint32_t teleHz = (uint32_t)P.tele_hz, streamHz = (uint32_t)P.stream_hz;
    while (tail != head) {
        const Sample s = ring[tail % SN];
        tail++;
        if (sub) {
            accU += teleHz;
            if (accU >= 500) {
                accU -= 500;
                int n = snprintf(ubuf + ulen, sizeof ubuf - ulen, "D,%lu,%.2f,%.2f,%.1f,%.3f,%.1f,%.2f,%u\n",
                                 (unsigned long)s.ms, s.th, s.al, s.u, s.w, s.thd, s.steps, s.mode);
                if (n > 0 && ulen + n < sizeof ubuf) ulen += n;
                if (ulen > sizeof ubuf - 100) { Net::sendData(ubuf, ulen); ulen = 0; lastUdp = millis(); }
            }
        }
        if (stream) {
            accS += streamHz;
            if (accS >= 500) {
                accS -= 500;
                Console::printf("%.2f,%.2f,%.1f,%.2f,%.2f,%d\n", s.th, s.al, s.u, s.w, s.steps - s.al, (int)s.mode);
            }
        }
    }
    if (ulen && millis() - lastUdp >= 20) { Net::sendData(ubuf, ulen); ulen = 0; lastUdp = millis(); }
    if (!sub) ulen = 0;

    Mode mm = mode;
    if ((mm == ARMED || mm == BALANCE || mm == SWINGUP) && !stream && liveView && millis() - lastLive >= 100) {
        lastLive = millis();
        Console::printf("%-7s t=%5.1fs  pend=%7.1f deg  pend_rate=%7.0f deg/s | arm=%7.1f deg  arm_steps=%7.1f deg  arm_speed=%6.0f deg/s  accel_cmd=%6.0f\n",
                        MODE_NAME[mm], (millis() - runT0) / 1000.0f, tTheta / DEG, tThd / DEG, tAlpha / DEG, tSteps / DEG,
                        tW / DEG, tU);
    }
    if (recDump) { recDump = false; Console::flushPosts(); dumpRecord(); }
    posPump();

    led.update(running(mm) ? SMC_STATE_VELOCITY : (mm == IDLE ? SMC_STATE_IDLE : SMC_STATE_POSITIONING));
}

// ======================================================== phone web page ===
// http://smc-furuta.local (or the board's IP / 192.168.4.1 on its own hotspot)
//   /      the page        /s?since=N   state + new console lines (JSON)
//   /c?q=  a console line (exactly as typed on USB / telnet)
// Small non-blocking HTTP server (replaces the Arduino WebServer, which waits up to
// 5 s on a phone that opened a connection and went quiet - browsers do that - and
// while it waits the telnet console and the UDP data stall too).
// One GET per connection, a few connections at once, nothing ever waits long.
static WiFiServer httpSrv(80);
static bool webUp = false;
struct HttpConn {
    WiFiClient c;
    char line[300];        // request line: GET /path?query HTTP/1.1
    uint16_t ln;
    uint8_t nl;            // consecutive line ends seen (2 = end of headers)
    bool lineDone, on;
    uint32_t t0;
};
static const int HC_N = 4;
static const uint32_t HC_IDLE_MS = 1500;     // drop a connection that sends nothing for this long
static HttpConn hconn[HC_N];

static void httpReply(WiFiClient &c, int code, const char *type, const char *body, size_t len, const char *cache) {
    char h[220];
    int n = snprintf(h, sizeof h, "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\nCache-Control: %s\r\nConnection: close\r\n\r\n",
                     code, code == 200 ? "OK" : code == 204 ? "No Content" : "Not Found", type, (unsigned)len, cache);
    c.write((const uint8_t *)h, n);
    if (len) c.write((const uint8_t *)body, len);
}

static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
// value of name=... in a query string (URL-decoded) into out; false if missing
static bool queryArg(const char *q, const char *name, char *out, size_t outLen) {
    size_t nl = strlen(name);
    while (q && *q) {
        if (!strncmp(q, name, nl) && q[nl] == '=') {
            const char *v = q + nl + 1;
            size_t o = 0;
            while (*v && *v != '&' && o + 1 < outLen) {
                char c = *v++;
                if (c == '+') c = ' ';
                else if (c == '%' && hexv(v[0]) >= 0 && hexv(v[1]) >= 0) { c = (char)(hexv(v[0]) * 16 + hexv(v[1])); v += 2; }
                out[o++] = c;
            }
            out[o] = 0;
            return true;
        }
        q = strchr(q, '&');
        if (q) q++;
    }
    return false;
}

static void jsonEsc(String &o, const char *t) {
    for (; *t; t++) {
        char c = *t;
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((uint8_t)c < 32) o += ' ';
        else o += c;
    }
}
static void logToJson(uint32_t seq, const char *line, void *ctx) {
    String &o = *(String *)ctx;
    if (o.endsWith("]")) o += ',';
    o += '['; o += seq; o += ",\""; jsonEsc(o, line); o += "\"]";
}
// the page shows the pendulum relative to the learned upright (trim), so a balanced
// pendulum draws straight up even when the sensor's zero is a few degrees off
static float webTh(float thDeg) {
    float t = thDeg - trim / DEG;
    while (t > 180) t -= 360;
    while (t <= -180) t += 360;
    return t;
}
static void webState(WiFiClient &c, const char *query) {
    char v[16];
    uint32_t since = queryArg(query, "since", v, sizeof v) ? strtoul(v, nullptr, 10) : 0;
    char head[200];
    snprintf(head, sizeof head, "{\"m\":\"%s\",\"th\":%.2f,\"al\":%.2f,\"w\":%.1f,\"lim\":%.0f,\"mlim\":%.0f,\"cal\":%d,\"log\":[",
             MODE_NAME[mode], webTh(tTheta / DEG), tAlpha / DEG, tW / DEG, P.arm_limit, P.move_limit, (int)calibrated);
    String o(head);
    o.reserve(1024);
    if (since < Console::logSeq()) {
        String lines;
        Console::logSince(since, logToJson, &lines);
        if (lines.startsWith(",")) lines.remove(0, 1);
        o += lines;
    }
    // pendulum + arm at 50 Hz since the page's last poll, so it can play the swing back smoothly
    uint32_t rh = ringHead, from = queryArg(query, "i", v, sizeof v) ? strtoul(v, nullptr, 10) + 10 : 0;
    if (rh > 400 && from + 400 < rh) from = rh - 400;               // at most the last 0.8 s
    from = (from + 9) / 10 * 10;
    uint32_t last = from >= 10 ? from - 10 : 0;
    o += "],\"h\":[";
    bool firstS = true;
    for (uint32_t k = from; k + 1 < rh; k += 10) {
        const Sample sm = ring[k % SN];
        char b[48];
        snprintf(b, sizeof b, "%s[%lu,%.2f,%.2f]", firstS ? "" : ",", (unsigned long)sm.ms, webTh(sm.th), sm.al);
        o += b;
        firstS = false;
        last = k;
    }
    o += "],\"i\":";
    o += last;
    o += "}";
    httpReply(c, 200, "application/json", o.c_str(), o.length(), "no-store");
}

static void httpHandle(HttpConn &h) {
    // "GET /path?query HTTP/1.1"
    bool isGet = !strncmp(h.line, "GET ", 4);
    char *sp1 = strchr(h.line, ' ');
    char *path = sp1 ? sp1 + 1 : h.line;
    char *sp2 = strchr(path, ' ');
    if (sp2) *sp2 = 0;
    char *query = strchr(path, '?');
    if (query) *query++ = 0;
    if (!isGet) { httpReply(h.c, 404, "text/plain", "GET only", 8, "no-store"); return; }

    if (!strcmp(path, "/")) httpReply(h.c, 200, "text/html", WEB_PAGE, sizeof(WEB_PAGE) - 1, "no-cache");
    else if (!strcmp(path, "/s")) webState(h.c, query ? query : "");
    else if (!strcmp(path, "/c")) {
        char q[160];
        if (query && queryArg(query, "q", q, sizeof q)) {
            String t(q);
            t.trim();
            if (t.length() > 150) t.remove(150);
            Console::inject(t.c_str());
        }
        httpReply(h.c, 200, "text/plain", "ok", 2, "no-store");
    }
    else if (!strcmp(path, "/favicon.ico")) httpReply(h.c, 204, "text/plain", "", 0, "max-age=86400");
    else httpReply(h.c, 404, "text/plain", "not found", 9, "no-store");
}

static void webBegin() {
    httpSrv.begin();
    httpSrv.setNoDelay(true);
    webUp = true;
}

static void webService() {
    if (!webUp) return;
    // take every new connection; if all slots are busy, the oldest one is dropped
    for (WiFiClient nc = httpSrv.accept(); nc; nc = httpSrv.accept()) {
        int slot = -1;
        for (int i = 0; i < HC_N && slot < 0; i++) if (!hconn[i].on) slot = i;
        if (slot < 0) {
            slot = 0;
            for (int i = 1; i < HC_N; i++) if ((int32_t)(hconn[i].t0 - hconn[slot].t0) < 0) slot = i;
            hconn[slot].c.stop();
        }
        HttpConn &h = hconn[slot];
        h.c = nc;
        h.c.setNoDelay(true);
        h.c.setTimeout(100);                 // a write to a stalled phone gives up quickly
        h.ln = 0; h.nl = 0; h.lineDone = false; h.on = true; h.t0 = millis();
    }
    for (int i = 0; i < HC_N; i++) {
        HttpConn &h = hconn[i];
        if (!h.on) continue;
        bool done = false;
        int avail = h.c.available();
        while (avail-- > 0 && !done) {
            int b = h.c.read();
            if (b < 0) break;
            if (!h.lineDone) {
                if (b == '\n') h.lineDone = true;
                else if (b != '\r' && h.ln < sizeof h.line - 1) h.line[h.ln++] = (char)b;
            }
            if (b == '\n') { if (++h.nl >= 2) done = true; }
            else if (b != '\r') h.nl = 0;
        }
        if (done) {
            h.line[h.ln] = 0;
            httpHandle(h);
            h.c.stop();
            h.on = false;
        } else if (!h.c.connected() || millis() - h.t0 > HC_IDLE_MS) {
            h.c.stop();
            h.on = false;
        }
    }
    static bool mdnsHttp = false;
    if (!mdnsHttp && WiFi.status() == WL_CONNECTED) { MDNS.addService("http", "tcp", 80); mdnsHttp = true; }
}

// ================================================================= public ===
void Furuta::begin() {
    Console::begin();
    led.begin(PIN_LED_STATUS);
    {
        esp_reset_reason_t r = esp_reset_reason();
        const char *why = r == ESP_RST_POWERON ? "power-on" : r == ESP_RST_SW ? "software" : r == ESP_RST_BROWNOUT ? "BROWN-OUT (supply dipped!)"
                        : r == ESP_RST_PANIC ? "CRASH (panic)" : (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) ? "WATCHDOG"
                        : r == ESP_RST_USB ? "USB" : r == ESP_RST_EXT ? "reset pin" : "other";
        Serial.printf("\n# SMC Furuta standalone firmware %s (reset: %s)\n", furutaVersionTag(), why);
    }

    Params::begin();

    // pendulum sensor: the SMC's own AS5600
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.setTimeOut(3);
    encFound = encBegin();
    uint8_t st = 0;
    if (encFound) encStatus(st);
    Serial.printf("# pendulum AS5600 ........ %s\n", !encFound ? "NOT FOUND" : (st & 0x20) ? "OK" : "found, but NO MAGNET");

    // motor driver: the type saved by the stock SMC firmware (SMC app setting)
    SmcConfig cfg;
    ConfigStore::load(cfg);
    switch (cfg.driver_type) {
        case SMC_DRV_TMC5160: gDriver = &gTmc5160; break;
        case SMC_DRV_A4988:   gDriver = &gA4988; break;
        default:              gDriver = &gTmc2209; break;
    }
    driverOk = gDriver->begin();
    Serial.printf("# motor driver ............ %s %s\n", gDriver->name(), driverOk ? "OK" : "(not answering - motor supply on?)");
    if (!axis.begin(gDriver)) Serial.println("# ERROR: stepper engine init failed");
    else Serial.printf("# step planner ............ %s\n", axis.ownPlanner() ? "in the control loop" : "library task (fallback)");
    Params::changedFlags = 0;

    loadCal();
    Serial.printf("# calibration ............ %s\n", calibrated ? "loaded from flash" : "none yet - run 'w'");

    Net::begin();
    webBegin();
    xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
    Serial.println("# type help for commands (USB here, or WiFi: telnet <board address> 23)");
    Serial.println("# phone / browser control: http://smc-furuta.local  (or the board's IP, 192.168.4.1 on its own hotspot)");
}

void Furuta::consoleLoop() {
    char line[160];
    for (;;) {
        pump();
        if (Console::readLine(line, sizeof line)) command(line);
        delay(1);
    }
}
