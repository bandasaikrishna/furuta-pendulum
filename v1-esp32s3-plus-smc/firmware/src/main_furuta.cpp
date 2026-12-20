// =============================================================================
//  Rotary (Furuta) inverted pendulum — CONTROLLER ESP32 firmware
//
//  [AS5600 pendulum encoder] --I2C--> [Controller ESP32] --CAN (or I2C)--> [SMC]
//
//  The controller runs the whole control law at 500 Hz and sends the SMC one
//  RUN_VELOCITY command per tick. The SMC runs in OPEN LOOP (no magnet on the
//  motor needed) and just spins the motor.
//
//  Serial Monitor: 921600 baud, line ending "Newline". The live CSV stream is
//  OFF by default so the monitor stays readable.
//
//    w          guided setup: checks every part and prints PASS / FAIL per step
//    b          catch: lift the pendulum by hand, the LQR grabs it near upright
//    u          swing-up from hanging, then LQR
//    x          stop (motor released)        - works at any time
//    p          status
//    r          live CSV stream on/off  (theta,alpha,u,w,follow,mode)
//  single steps (the wizard runs these for you):
//    c calibrate hanging | z zero arm | t sign test | m motor test | s resend SMC settings
//  tuning:
//    d <ms>     delay compensation       k a b c d   LQR gains
//
//  Calibration (hanging angle + direction) is saved in flash and reloaded at boot.
// =============================================================================
#include "common.h"
#include <Preferences.h>
#include <esp_system.h>

static SmcLink& smc = smcLink();
static SmcAxis arm(smc);
static AS5600 pendEnc;
static Preferences prefs;

enum Mode : uint8_t { IDLE, ARMED, BALANCE, SWINGUP, SIGNTEST, CALIB, MOVETEST, STILLTEST };
static const char* MODE_NAME[] = {"IDLE", "ARMED", "BALANCE", "SWINGUP", "SIGNTEST", "CALIB", "MOVETEST", "STILLTEST"};
static volatile Mode mode = IDLE;
static volatile Mode reqMode = IDLE;
static volatile bool modeRequested = false, reqZero = false, reqConfig = false;

static float K[4] = FUR_K;
// Stiffer gains for the first second after a swing-up catch (LQR with 4x arm-angle and
// 4x arm-speed weight, same model). The pendulum arrives with speed, and these keep the
// arm excursion of the catch smaller. Blended into K over 1.0 .. 1.5 s.
static const float KC[4] = {-25.1472f, -17.8908f, -411.7353f, -57.3182f};
static DelayPredictor pred;
static volatile float reqDelayMs = -1;
static volatile float thdLpfHz = FUR_THD_LPF_HZ;   // pendulum-rate filter (live: 'f <Hz>')
// notch on the balance command at the arm's vibration frequency (live: 'n <Hz> [Q]', n 0 = off)
static volatile float notchHz = FUR_NOTCH_HZ, notchQ = FUR_NOTCH_Q;
static volatile float reqSpread = -1;              // SMC SpreadCycle threshold (live: 'sp <deg/s>')
static volatile float rawDown = 0;
static volatile float pendDir = FUR_PEND_DIR;
static volatile bool calibrated = false, saveCal = false;
// upright trim: the AS5600 reading at true "balanced" is rarely exactly 180 deg from the
// hanging reading (magnet tilt / off-centre). An offset of -1.7 deg made the arm drift
// ~40 deg and hover there. The trim is learned while balancing and saved to flash.
static volatile float trim = 0;
// arm angle command while balancing ('a <deg>' absolute, 'j <deg>' relative), handed to the control task
static volatile bool tgtNew = false, tgtRel = false;
static volatile float tgtDeg = 0, tgtSpeed = FUR_MOVE_SPEED_DEG_S;
static volatile float suA = FUR_SU_A, suEref = FUR_SU_EREF, suKa = FUR_SU_KA, suKad = FUR_SU_KAD;
static volatile uint32_t balMs = 0;
static bool stream = false;

static volatile float tTheta = 0, tAlpha = 0, tU = 0, tW = 0, tFollow = 0, tThd = 0, tSmcPos = 0;

// ---- flight recorder: last 4 s of every catch / balance / swing-up at 100 Hz, dumped
//      automatically when the run ends (so you see what happened right before the stop)
struct Rec { uint16_t t; int16_t th, thd, al, sp, w; int16_t u; uint8_t m; };
static const int REC_N = 400;
static Rec rec[REC_N];
static volatile int recHead = 0, recCount = 0;
static volatile bool recDump = false;
static volatile uint32_t recT0 = 0;
static float smcPos0 = 0;
static volatile uint32_t tLoopUs = 0;

// results of the test modes, read by the wizard
static volatile bool resDone = false;
static volatile float resA = 0, resB = 0, resC = 0;
static volatile uint8_t magStatus = 0;     // AS5600 STATUS register (MD 0x20, ML 0x10, MH 0x08)
static volatile bool magRead = false;

// ---- message queue (control task -> serial), so no message gets lost ----
static char msgQ[8][112];
static volatile uint8_t qHead = 0, qTail = 0;
static void post(const char* s) {
  uint8_t n = (qHead + 1) & 7;
  if (n == qTail) return;                  // full: drop
  strncpy(msgQ[qHead], s, 111); msgQ[qHead][111] = 0;
  qHead = n;
}
static void flushMsgs() {
  while (qTail != qHead) { Serial.println(msgQ[qTail]); qTail = (qTail + 1) & 7; }
}

static bool running(Mode m) { return m == BALANCE || m == SWINGUP || m == SIGNTEST || m == MOVETEST; }

static void controlTask(void*) {
  const float dt = FUR_DT_MS * 1e-3f;
  float a_lpf = dt / (dt + 1.0f / (2 * PI * thdLpfHz)), lpfHzNow = thdLpfHz;
  float w = 0, thPrev = 0, thd = 0;
  bool first = true;
  int calN = 0; float calS = 0, calC = 0, calMin = 0, calMax = 0;
  int tT = 0; float tTh0 = 0, tDth = 0, mvPeak = 0, mvP0 = 0, stMin = 0, stMax = 0;
  int suT = 0;
  float suCenter = 0;                         // arm angle the swing-up swings around (= where 'u' was given)
  // commanded arm position while balancing: target, and a smooth reference that moves towards it
  // (speed limited, acceleration limited) so the pendulum is never jerked
  float tgt = 0, rp = 0, rv = 0; bool moving = false;
  int nearMiss = 0, nmT = 0; float thdPrev = 0; // swing-up turnarounds close to the top without a catch
  bool fromSwing = false; int suTries = 0;   // automatic retry after a failed catch
  // "hanging still" average of the raw magnet angle, used to catch a magnet that has
  // slipped on the shaft (the hanging position is the down reference by physics)
  float stillS = 0, stillC = 0; int stillN = 0;
  uint16_t raw = 0;
  int i2cErr = 0;
  pred.init(9.81f / FUR_LE, -FUR_ARM_R / FUR_LE, dt, FUR_DELAY_MS);

  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(FUR_DT_MS));
    uint32_t t0 = micros();
    smc.service();

    // ---- SMC link watch: reboot detection + automatic reconnect ----
    {
      static uint32_t lastCount = 0, lastTs = 0, lastTry = 0;
      static bool down = false;
      uint32_t cnt = smc.teleCount();
      if (cnt != lastCount) {
        lastCount = cnt;
        uint32_t ts = smc.telemetry().timestamp_ms;
        if (lastTs && ts + 500 < lastTs) {
          char b[112];
          snprintf(b, sizeof b, "# !! SMC REBOOTED (its uptime went %lu s -> %lu s): supply dip / brown-out on the SMC?",
                   (unsigned long)(lastTs / 1000), (unsigned long)(ts / 1000));
          post(b);
          if (mode != IDLE) mode = IDLE;
          reqConfig = true;                         // it forgot open loop etc.
        }
        lastTs = ts;
        if (down) { down = false; post("# SMC link is back"); }
      }
      uint32_t silent = millis() - smc.lastRxMs();
      if (smc.haveTelemetry() && silent > SMC_LINK_TIMEOUT_MS && !down) {
        down = true;
        char b[112], dg[96];
        smc.diag(dg, sizeof dg);
        snprintf(b, sizeof b, "# !! SMC silent for %lu ms. %s", (unsigned long)silent, dg);
        post(b);
      }
      if (down && mode == IDLE && silent > 1000 && millis() - lastTry > 3000) {
        lastTry = millis();
        post("# SMC silent - asking it to resume telemetry ...");
        SmcTelemetryCfg tc{1, SMC_TELEMETRY_HZ};
        smc.send(SMC_CMD_ENABLE_TELEMETRY, &tc, sizeof(tc));   // a rebooted SMC answers this;
        // the uptime check above then spots the reboot and resends all settings
      }
    }

    if (reqConfig) { reqConfig = false; arm.release(); mode = IDLE;
                     post(smc.configureForBalancing() ? "# SMC settings sent: all ACK" : "# SMC settings: some FAILED (check CAN wiring / node id)"); }
    if (modeRequested) {
      modeRequested = false;
      Mode m = reqMode;
      if ((m == ARMED || m == SWINGUP || m == SIGNTEST) && !calibrated) {
        post("# NOT CALIBRATED: run the guided setup 'w' (or hang still and send 'c')");
      } else {
        if (m == CALIB) { calN = 0; calS = calC = 0; calMin = 1e9; calMax = -1e9; trim = 0; }
        if (m == ARMED || m == SWINGUP) balMs = 0;
        if ((m == ARMED || m == SWINGUP) && stillN >= 250) {
          float est = atan2f(stillS, stillC);
          float off = wrapPi(est - rawDown);
          if (fabsf(off) > FUR_DOWN_SLIP_DEG * DEG) {
            rawDown = est; saveCal = true;
            char b[160];
            snprintf(b, sizeof b, "# !! hanging position moved %+.1f deg since calibration (magnet/cap slipped on the shaft?)"
                                  " -> re-zeroed and saved. Tighten the magnet cap grub screw.", off / DEG);
            post(b);
          }
        }
        if (m == SIGNTEST || m == MOVETEST || m == STILLTEST) { tT = 0; resDone = false; }
        if (m == SWINGUP || m == SIGNTEST || m == MOVETEST) w = 0;
        if (m == SWINGUP) {
          // swing up from where the arm is now: the swing is centred on this angle and the
          // balance after the catch holds the arm here
          suT = 0; suTries = 0; nearMiss = 0; nmT = 0;
          suCenter = arm.position();
          if (fabsf(suCenter) > 60 * DEG) {
            char b[128];
            snprintf(b, sizeof b, "# note: arm at %+.0f deg - the swing needs ~80 deg each side; the cable limit (150) may stop it. Centre + 'z' first",
                     suCenter / DEG);
            post(b);
          }
        }
        if (m == ARMED) fromSwing = false;
        mode = m;
      }
    }
    // ---- keep the arm angle in step with the SMC's step count ----
    // The controller integrates the speeds it sends; the SMC rounds speeds below 2 deg/s to
    // a stop, so the two slowly drift apart (~12 deg in 30 s). On every telemetry frame the
    // arm angle is nudged towards the SMC position (compared with the arm angle ~30 ms ago,
    // the telemetry age), time constant FUR_SMC_SYNC_TAU_S.
    {
      static float hist[32]; static uint8_t hi = 0;
      static bool zeroValid = false; static float smcZero = 0; static uint32_t lastCnt = 0;
      hist[hi] = arm.position(); hi = (hi + 1) & 31;
      if (reqZero) { reqZero = false; arm.zero(); zeroValid = false; for (float& h : hist) h = 0; }
      uint32_t cnt = smc.teleCount();
      if (smc.haveTelemetry() && cnt != lastCnt) {
        lastCnt = cnt;
        float smcRad = smc.telemetry().position_deg * DEG;
        float old = hist[(hi - 1 - 15) & 31];                  // 15 ticks = 30 ms ago
        if (!zeroValid) { smcZero = smcRad - arm.position(); zeroValid = true; }
        float err = (smcRad - smcZero) - old;
        if (fabsf(err) > 90 * DEG) smcZero = smcRad - arm.position();   // SMC rebooted / jumped: resync
        else arm.nudge(err * (1.0f / (SMC_TELEMETRY_HZ * FUR_SMC_SYNC_TAU_S)));
      }
    }
    if (reqDelayMs >= 0) { pred.setDelayMs(reqDelayMs); reqDelayMs = -1; }
    // notch coefficients (RBJ biquad) when the setting changes
    static float nHzNow = -1, nQNow = -1, nb0 = 1, nb1 = 0, nb2 = 0, na1 = 0, na2 = 0;
    if (nHzNow != notchHz || nQNow != notchQ) {
      nHzNow = notchHz; nQNow = notchQ;
      if (nHzNow > 0) {
        float w0 = 2 * PI * nHzNow * dt, al = sinf(w0) / (2 * nQNow), c0 = cosf(w0), a0 = 1 + al;
        nb0 = 1 / a0; nb1 = -2 * c0 / a0; nb2 = 1 / a0; na1 = -2 * c0 / a0; na2 = (1 - al) / a0;
      } else { nb0 = 1; nb1 = nb2 = na1 = na2 = 0; }
    }
    if (lpfHzNow != thdLpfHz) { lpfHzNow = thdLpfHz; a_lpf = dt / (dt + 1.0f / (2 * PI * lpfHzNow)); }
    if (reqSpread >= 0 && mode == IDLE) {
      float sp = reqSpread; reqSpread = -1;
      bool ok = smc.sendWaitAck(SMC_CMD_SET_SPREAD_THRESH, &sp, 4);
      char b[96]; snprintf(b, sizeof b, "# SMC SpreadCycle above %.1f deg/s: %s", sp, ok ? "ACK" : "FAILED"); post(b);
    }
    if (magRead) { uint8_t s = 0; pendEnc.status(s); magStatus = s; magRead = false; }

    // ---- pendulum sensor ----
    if (!pendEnc.readRaw(raw)) {
      if (++i2cErr > 5 && mode != IDLE) { mode = IDLE; post("# STOP: pendulum AS5600 not answering (I2C)"); }
    } else i2cErr = 0;
    float rawRad = AS5600::rawToRad(raw);
    float th = wrapPi(pendDir * wrapPi(rawRad - rawDown) + PI);   // 0 = upright, +/-180 = hanging
    if (first) { thPrev = th; first = false; }
    thd += a_lpf * (wrapPi(th - thPrev) / dt - thd);
    thPrev = th;
    float alpha = arm.position();
    // hanging-still tracker (~0.5 s sliding average while the pendulum hangs motionless)
    if (fabsf(thd) < 0.05f && fabsf(wrapPi(th - PI)) < 30 * DEG) {
      if (stillN >= 250) { stillS *= 0.996f; stillC *= 0.996f; } else stillN++;
      stillS += sinf(rawRad); stillC += cosf(rawRad);
    } else { stillN = 0; stillS = stillC = 0; }

    // ---- controller / test modes ----
    float u = 0;
    bool wDirect = false;                   // MOVETEST sets w directly
    switch (mode) {
      case CALIB: {
        calS += sinf(rawRad); calC += cosf(rawRad);
        float d = wrapPi(rawRad - atan2f(calS, calC)) / DEG;
        if (calN > 10) { calMin = fminf(calMin, d); calMax = fmaxf(calMax, d); }
        if (++calN >= 250) {
          resA = calMax - calMin;             // spread while calibrating [deg]
          if (resA < 1.0f) { rawDown = atan2f(calS, calC); calibrated = true; saveCal = true; }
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
      case MOVETEST: {
        // arm out +30 deg and back in 1 s (sine velocity), SMC reports its step position
        const float T = 1.0f, A = (30.0f * DEG) * PI / T;
        float t = tT * dt;
        if (tT == 0) mvP0 = smc.telemetry().position_deg, mvPeak = 0;
        float p = smc.telemetry().position_deg - mvP0;
        if (fabsf(p) > fabsf(mvPeak)) mvPeak = p;
        wDirect = true;
        w = t < T ? A * sinf(2 * PI * t / T) : 0.0f;
        if (++tT * FUR_DT_MS > 1600) {
          resA = mvPeak; resB = smc.telemetry().position_deg - mvP0; resDone = true; mode = IDLE;
        }
        break;
      }
      case ARMED:
        if (fabsf(th) < FUR_CATCH_DEG * DEG) { w = 0; mode = BALANCE; post("# caught -> BALANCE (send x to stop)"); }
        break;
      case SWINGUP: {
        // Energy pumping, measured on the real pendulum (fit of the swing records):
        // Le = 0.172 m and strong damping (~0.5 /s). The old law (gain x energy error)
        // settled where pumping = friction, ~45 deg short of upright. Now:
        //  * full accel A while the energy is short (saturates once within ~1/3 of EREF)
        //  * only pump in the LOWER half (taper to 0 above horizontal), so the arm
        //    coasts back towards the centre and arrives slow -> easy catch
        float E = 0.5f * FUR_SU_LE * thd * thd + 9.81f * (cosf(th) - 1.0f);
        float c = cosf(th);
        // Pump through the WHOLE swing while far from the top (the arm then speeds up in the
        // lower half and slows down again in the upper half - both add energy). Only in the
        // last ~45 deg (E > FUR_SU_EGATE) pump in the lower half alone, so it arrives slowly.
        // (Pumping only in the lower half all the way stalled ~60-70 deg short on a stiffer joint.)
        // Near misses: the pendulum turns back within 50 deg of the top without being caught.
        // After 2 of them the lower-half-only pumping is too weak for this joint (it hovers
        // 25-55 deg short), so pump through the whole swing until the energy reaches the top (E = 0).
        nmT++;
        if (thdPrev * thd < 0 && fabsf(th) < 50 * DEG && nmT * FUR_DT_MS > 200) { nearMiss++; nmT = 0; }
        thdPrev = thd;
        bool relax = nearMiss >= 2 && E < 0;
        float gate = relax ? clampf((0.77f - c) / 0.27f, 0.0f, 1.0f)        // pump up to 60 deg from the top, then coast in
                   : (E > FUR_SU_EGATE ? clampf(-c * 3.0f, 0.0f, 1.0f) : 1.0f);
        u = suA * clampf(3.0f * (E - suEref), -1.0f, 1.0f) * tanhf(thd * c / 0.5f) * gate;
        // start kick: a pendulum hanging dead still has E = -2g and thd = 0, so the energy
        // law alone gives u = 0 forever. Kick the arm for 80 ms whenever it is (almost)
        // at rest at the bottom.
        bool atRest = E < -19.3f && c < -0.97f;
        if (atRest) suT++; else suT = 0;
        if (suT > 0 && (suT % 750) < 40) u += 60.0f;   // 80 ms kick, repeated every 1.5 s
        u += -suKa * (alpha - suCenter) - suKad * w;
        { float um = fmaxf(suA, 60.0f); u = clampf(u, -um, um); }
        // Arm brake: after a missed catch the arm can still be flying (1400 deg/s was seen),
        // far more than the 60 rad/s2 swing-up law can stop before the cable limit.
        if (fabsf(w) > 12.0f || (alpha * w > 0 && fabsf(alpha) + w * w / (2 * 60.0f) > 130 * DEG))
          u = w > 0 ? -300.0f : 300.0f;
        // Catch only if the pendulum has (nearly) enough energy to reach the top by itself.
        // A slow arrival at 30 deg would fall back, and the balance loop then throws the arm
        // past the cable limit trying to lift it - better to swing once more.
        // ... and only with the arm nearly still: the balance gains feed arm speed back
        // positively (that is how a Furuta LQR works), so a catch at 290 deg/s ran away.
        if (((fabsf(th) < FUR_SU_CATCH_DEG * DEG && E > FUR_SU_CATCH_EMIN) || fabsf(th) < 12.0f * DEG) && E < FUR_SU_CATCH_EMAX && fabsf(w) < 3.0f) {
          mode = BALANCE; balMs = 0; fromSwing = true;
          char b[96];
          snprintf(b, sizeof b, "# swing-up done -> BALANCE (arm %.0f deg, arm speed %.0f deg/s, pend rate %.0f deg/s)",
                   alpha / DEG, w / DEG, thd / DEG);
          post(b);
        }
        break;
      }
      case BALANCE: {
        float thP, thdP;
        balMs += FUR_DT_MS;
        if (balMs > 1000 && fabsf(th) < 5 * DEG) {
          trim += (th - trim) * dt / FUR_TRIM_TAU_S;
          trim -= FUR_ARM_HOLD_KI * (alpha - rp) * dt;   // arm off its reference -> lean the target: arm walks back
          trim = clampf(trim, -6 * DEG, 6 * DEG);
        }
        pred.predict(th - trim, thd, thP, thdP);
        float k[4];
        for (int i = 0; i < 4; i++) {
          float b = !fromSwing || balMs >= 1500 ? 1.0f : (balMs <= 1000 ? 0.0f : (balMs - 1000) / 500.0f);
          k[i] = KC[i] + (K[i] - KC[i]) * b;
        }
        // ---- commanded arm angle ----
        if (balMs == FUR_DT_MS) {                  // every catch: hold the arm where the swing-up started (0 for 'b')
          tgt = rp = fromSwing ? clampf(suCenter, -FUR_MOVE_LIMIT_DEG * DEG, FUR_MOVE_LIMIT_DEG * DEG) : 0.0f;
          rv = 0; moving = false; tgtNew = false;
        }
        if (tgtNew) {
          tgtNew = false;
          float t = (tgtRel ? tgt / DEG + tgtDeg : tgtDeg);
          float lim = FUR_MOVE_LIMIT_DEG;
          if (t > lim || t < -lim) { char b[96]; snprintf(b, sizeof b, "# arm target limited to %+.0f deg (cable)", t > 0 ? lim : -lim); post(b); }
          tgt = clampf(t, -lim, lim) * DEG; moving = true;
        }
        if (balMs > 1500) {                        // let the catch settle first
          const float amax = FUR_MOVE_ACCEL_DEG_S2 * DEG, vmax = tgtSpeed * DEG;
          float e = tgt - rp;
          float vdes = (e > 0 ? 1.0f : -1.0f) * fminf(vmax, sqrtf(2.0f * amax * fabsf(e)));
          rv += clampf(vdes - rv, -amax * dt, amax * dt);
          rp += rv * dt;
          if (fabsf(e) < 0.05f * DEG && fabsf(rv) < 2.0f * DEG) { rp = tgt; rv = 0; }
          if (moving && rp == tgt) {
            moving = false;
            char b[64]; snprintf(b, sizeof b, "# arm target %+.0f deg reached", tgt / DEG); post(b);
          }
        }
        // arm reference = rp, arm speed reference = rv (feed-forward, so the speed term does not brake the move)
        u = -(k[0] * (alpha - rp) + k[1] * (w - rv) + k[2] * thP + k[3] * thdP);
        // notch: the firm arm on the stepper vibrates at ~21 Hz and the balance loop kept
        // feeding it (85-90% of the command was a 15-30 Hz buzz). Removing that band from
        // the command breaks the loop; the balance itself works at 1-5 Hz and is unaffected.
        {
          static float x1, x2, y1, y2;
          if (balMs == FUR_DT_MS) { x1 = x2 = y1 = y2 = u; }          // start without a jump
          float y = nb0 * u + nb1 * x1 + nb2 * x2 - na1 * y1 - na2 * y2;
          x2 = x1; x1 = u; y2 = y1; y1 = y; u = y;
        }
        if (balMs > 3000) suTries = 0;                 // a catch that held counts as success
        // a catch that is throwing the arm into the cable limit is lost: give up early and
        // swing again (the swing-up brakes the arm) instead of hitting the limit
        bool armLost = alpha * w > 0 && fabsf(alpha) + w * w / (2 * 200.0f) > 130 * DEG;
        if (fabsf(th) > FUR_FALL_DEG * DEG || (fromSwing && armLost)) {
          char b[112];
          if (fromSwing && suTries < FUR_SU_RETRIES) {  // missed the catch: just swing again
            suTries++; mode = SWINGUP; suT = 0; nearMiss = 0; nmT = 0;
            snprintf(b, sizeof(b), "# catch missed after %.1f s (arm %.0f deg) -> swinging again (try %d of %d)",
                     balMs / 1000.0f, alpha / DEG, suTries, FUR_SU_RETRIES);
          } else {
            mode = IDLE;
            if (fabsf(th) > FUR_FALL_DEG * DEG)
              snprintf(b, sizeof(b), "# STOP: pendulum fell past %.0f deg after %.1f s (arm at %.0f deg)", FUR_FALL_DEG, balMs / 1000.0f, alpha / DEG);
            else
              snprintf(b, sizeof(b), "# STOP: catch heading for the cable limit (arm at %.0f deg)", alpha / DEG);
          }
          post(b);
        }
        break;
      }
      case SIGNTEST: {
        // +100 rad/s^2 for 60 ms then -100 for 60 ms. A hanging pendulum lags the arm,
        // so (per the model) theta must INCREASE.
        if (tT == 0) tTh0 = th;
        int ms = tT * FUR_DT_MS;
        u = ms < 60 ? 100.0f : (ms < 120 ? -100.0f : 0.0f);
        if (ms == 60) tDth = wrapPi(th - tTh0);
        if (++tT * FUR_DT_MS > 400) { resA = tDth / DEG; resDone = true; mode = IDLE; }
        break;
      }
      default: break;
    }

    // ---- safety ----
    if (running(mode)) {
      if (mode != SIGNTEST && mode != MOVETEST && fabsf(alpha) > FUR_ARM_LIMIT_DEG * DEG) {
        mode = IDLE; post("# STOP: arm passed +/-150 deg (cable limit). Centre the arm, 'z', try again");
      }
      if (smc.haveTelemetry() && smc.followErrorValid() &&
          fabsf(smc.telemetry().follow_error_deg) > SMC_FOLLOW_ERR_LIMIT_DEG) {
        mode = IDLE; post("# STOP: SMC reports lost steps");
      }
      if (millis() - smc.lastRxMs() > SMC_LINK_TIMEOUT_MS) {
        char b[112];
        snprintf(b, sizeof b, "# STOP: SMC link lost in %s (arm at %.0f deg, w %.1f rad/s)", MODE_NAME[mode], alpha / DEG, w);
        mode = IDLE; post(b);
      }
    }

    // ---- actuate ----
    if (running(mode)) {
      if (!wDirect) {
        u = clampf(u, -FUR_U_MAX, FUR_U_MAX);
        float wNew = clampf(w + u * dt, -FUR_W_MAX, FUR_W_MAX);
        pred.push((wNew - w) / dt);
        w = wNew;
      } else pred.push(0);
      arm.setVelocity(w, dt);
    } else {
      w = 0;
      pred.push(0);
      arm.release();
    }

    // ---- recorder ----
    {
      static Mode prev = IDLE;
      static int sub = 0;
      bool rec_on = mode == ARMED || mode == BALANCE || mode == SWINGUP;
      bool was_on = prev == ARMED || prev == BALANCE || prev == SWINGUP;
      if (rec_on && !was_on) { recHead = 0; recCount = 0; recT0 = millis(); smcPos0 = smc.telemetry().position_deg; sub = 0; }
      if (rec_on && ++sub >= 5) {                // 100 Hz
        sub = 0;
        Rec& r = rec[recHead];
        r.t = (uint16_t)(millis() - recT0);
        r.th = (int16_t)(th / DEG * 100);
        r.thd = (int16_t)clampf(thd / DEG * 10, -32000, 32000);
        r.al = (int16_t)clampf(alpha / DEG * 10, -32000, 32000);
        r.sp = (int16_t)clampf((smc.telemetry().position_deg - smcPos0) * 10, -32000, 32000);
        r.w = (int16_t)clampf(w / DEG, -32000, 32000);
        r.u = (int16_t)clampf(u, -32000, 32000);
        r.m = mode;
        recHead = (recHead + 1) % REC_N;
        if (recCount < REC_N) recCount++;
      }
      if (was_on && !rec_on) {
        recDump = true;
        if (balMs > 3000) {
          saveCal = true;
          char b[112]; snprintf(b, sizeof b, "# balanced %.1f s, upright trim learned: %+.2f deg (saved)", balMs / 1000.0f, trim / DEG);
          post(b);
        }
      }
      prev = mode;
    }

    tTheta = th; tAlpha = alpha; tU = u; tW = w; tThd = thd;
    tSmcPos = smc.telemetry().position_deg - smcPos0;
    tFollow = smc.telemetry().follow_error_deg;
    tLoopUs = micros() - t0;
  }
}

static void request(Mode m) { reqMode = m; modeRequested = true; }

// ============================================================ guided setup ===
static bool abortWiz = false;
// wait for Enter (or 'x' = abort); keeps printing control-task messages
static bool waitEnter(const char* prompt) {
  Serial.printf("\n>> %s\n   press Enter to continue (x = abort)\n", prompt);
  String line;
  for (;;) {
    flushMsgs();
    if (readLine(line)) {
      if (line.length() && (line[0] == 'x' || line[0] == 'X')) { abortWiz = true; request(IDLE); Serial.println("# setup aborted"); return false; }
      return true;
    }
    delay(5);
  }
}
static bool runAndWait(Mode m, uint32_t timeoutMs) {
  resDone = false;
  request(m);
  uint32_t t0 = millis();
  while (!resDone && millis() - t0 < timeoutMs) { flushMsgs(); delay(5); }
  return resDone;
}
static void verdict(int n, const char* what, bool ok, const char* detail) {
  Serial.printf("[%d] %-28s %s   %s\n", n, what, ok ? "PASS" : "FAIL", detail);
}

static void wizard() {
  abortWiz = false;
  bool was = stream; stream = false;
  char d[160];
  Serial.println("\n================ GUIDED SETUP ================");
  Serial.println("Keep the arm's sweep area clear. Type x + Enter at any prompt to stop.");

  // 1. SMC link and open loop
  request(IDLE); delay(50);
  reqConfig = true; delay(1500); flushMsgs();
  const SmcTelemetry& t = smc.telemetry();
  bool linkOk = smc.haveTelemetry() && millis() - smc.lastRxMs() < 300;
  snprintf(d, sizeof d, "telemetry %s, %lu frames", linkOk ? "arriving" : "MISSING", (unsigned long)smc.teleCount());
  verdict(1, "SMC CAN link", linkOk, d);
  { char dg[96]; smc.diag(dg, sizeof dg); if (dg[0]) Serial.printf("    %s\n", dg); }
  if (!linkOk) { Serial.printf("    -> check CANH/CANL, 120R, GND, SMC power, node id 0x%02X (config.h SMC_NODE_ID)\n", SMC_NODE_ID); goto done; }
  snprintf(d, sizeof d, "loop_mode=%s", t.loop_mode == SMC_LOOP_OPEN ? "OPEN" : "CLOSED");
  verdict(2, "SMC in open loop", t.loop_mode == SMC_LOOP_OPEN, d);
  if (t.loop_mode != SMC_LOOP_OPEN) { Serial.println("    -> the SMC refused SET_LOOP_MODE open. Set loop mode to OPEN in the SMC GUI and save, then rerun 'w'"); goto done; }
  snprintf(d, sizeof d, "state=%u fault=%s", t.motion_state, smcResultName(t.fault_code));
  verdict(3, "SMC no fault", t.motion_state != SMC_STATE_FAULT, d);
  if (t.motion_state == SMC_STATE_FAULT) { Serial.println("    -> clear the fault in the SMC GUI (or power-cycle the SMC), then rerun 'w'"); goto done; }

  // 2. pendulum sensor
  if (!waitEnter("Let the pendulum HANG and hold it completely still (or let it settle)")) goto done;
  magRead = true; delay(20);
  {
    uint8_t s = magStatus;
    bool md = s & 0x20, ml = s & 0x10, mh = s & 0x08;
    snprintf(d, sizeof d, "status 0x%02X: %s", s, !md ? "NO MAGNET / not found" : mh ? "too strong (too close)" : ml ? "too weak (too far)" : "magnet OK");
    verdict(4, "AS5600 magnet", md && !ml && !mh, d);
    if (!md) { Serial.println("    -> check AS5600 wiring and the magnet in the cap"); goto done; }
  }
  if (!runAndWait(STILLTEST, 2000)) { verdict(5, "AS5600 reading stable", false, "no result"); goto done; }
  snprintf(d, sizeof d, "noise %.2f deg over 1 s (raw %.1f deg)", resA, resB);
  verdict(5, "AS5600 reading stable", resA < 0.6f, d);
  if (resA >= 0.6f) { Serial.println("    -> pendulum was moving, or the reading is noisy (I2C pull-ups, cable). Rerun 'w'"); goto done; }

  // 3. calibrate hanging
  if (!runAndWait(CALIB, 2000)) { verdict(6, "Calibrate hanging", false, "no result"); goto done; }
  delay(30);
  snprintf(d, sizeof d, "theta now %.1f deg (should be +/-180), spread %.2f deg", tTheta / DEG, resA);
  verdict(6, "Calibrate hanging", calibrated && fabsf(fabsf(tTheta / DEG) - 180.0f) < 3.0f && resA < 1.0f, d);
  if (!calibrated || resA >= 1.0f) { Serial.println("    -> pendulum moved during calibration. Rerun 'w'"); goto done; }

  // 4. arm zero
  if (!waitEnter("Turn the ARM by hand to its centre position (cable loop relaxed). Keep the pendulum hanging")) goto done;
  reqZero = true; delay(20);
  verdict(7, "Arm zero", true, "arm angle set to 0 here");

  // 5. motor test
  if (!waitEnter("MOTOR TEST: the arm will swing ~30 deg and come back. Keep clear")) goto done;
  if (!runAndWait(MOVETEST, 3000)) { verdict(8, "Motor moves (open loop)", false, "no result"); goto done; }
  snprintf(d, sizeof d, "SMC step position: peak %+.1f deg (want +30), end %+.1f deg (want 0)", resA, resB);
  {
    bool ok = fabsf(resA - 30.0f) < 6.0f && fabsf(resB) < 4.0f;
    verdict(8, "Motor moves (open loop)", ok, d);
    if (fabsf(resA) < 3.0f) { Serial.println("    -> the SMC did not step: check motor power (12-24 V), SMC enable/fault, and 'p' for NACKs"); goto done; }
    if (resA < 0) Serial.println("    -> arm ran NEGATIVE. That's fine: the sign test below takes care of it");
    if (!waitEnter("Did the ARM physically swing ~30 deg and return? (if it buzzed but did not move, the motor current or wiring is wrong)")) goto done;
  }

  // 6. sign test (+ auto flip)
  if (!waitEnter("SIGN TEST: let the pendulum hang still again. The arm twitches once")) goto done;
  for (int attempt = 0; attempt < 2; attempt++) {
    if (!runAndWait(SIGNTEST, 2000)) { verdict(9, "Sign test", false, "no result"); goto done; }
    float dth = resA;
    if (fabsf(dth) < 0.3f) {
      snprintf(d, sizeof d, "pendulum moved only %+.2f deg", dth);
      verdict(9, "Sign test", false, d);
      Serial.println("    -> the twitch did not move the pendulum: check the arm really moves (step 8), and the shaft turns freely");
      goto done;
    }
    if (dth > 0) {
      snprintf(d, sizeof d, "dtheta %+.2f deg, direction %+d", dth, (int)pendDir);
      verdict(9, "Sign test", true, d);
      break;
    }
    pendDir = -pendDir;
    saveCal = true;
    Serial.printf("[9] Sign test: direction was wrong (dtheta %+.2f) -> flipped to %+d and saved. Re-checking...\n", dth, (int)pendDir);
    reqMode = CALIB; modeRequested = true;              // theta changes with the flip: recalibrate
    runAndWait(CALIB, 2000);
    delay(300);
    if (attempt == 1) { verdict(9, "Sign test", false, "still wrong after flip"); goto done; }
  }

  Serial.println("\n============ SETUP PASSED ============");
  Serial.println("Calibration is saved and reloads at power-up (no need to redo it unless you remove the pendulum).");
  Serial.println("Next:  b  = catch test: lift the pendulum SLOWLY to upright, it takes over near the top");
  Serial.println("       u  = swing-up from hanging        x = stop        r = live data on/off");
done:
  flushMsgs();
  stream = was;
}

// ================================================================= setup =====
void setup() {
  Serial.begin(921600);
  delay(300);
  Serial.println("\n# SMC Furuta pendulum - controller ESP32");
  {
    esp_reset_reason_t r = esp_reset_reason();
    const char* why = r == ESP_RST_POWERON ? "power-on" : r == ESP_RST_SW ? "software" : r == ESP_RST_BROWNOUT ? "BROWN-OUT (3.3 V dipped!)"
                    : r == ESP_RST_PANIC ? "CRASH (panic)" : (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) ? "WATCHDOG"
                    : r == ESP_RST_USB ? "USB" : r == ESP_RST_EXT ? "reset pin" : "other";
    Serial.printf("# controller reset reason .. %s\n", why);
  }
  Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ_HZ);
  Wire.setTimeOut(3);
  bool enc = pendEnc.begin(Wire, ADDR_AS5600);
  Serial.printf("# pendulum AS5600 ........ %s\n", !enc ? "NOT FOUND (check SDA/SCL/3V3/GND)" : pendEnc.magnetOK() ? "OK" : "found, but NO MAGNET");

  prefs.begin("furuta", false);
  if (prefs.getBool("cal", false)) {
    rawDown = prefs.getFloat("down", 0);
    trim = prefs.getFloat("trim", 0);
    pendDir = prefs.getFloat("dir", FUR_PEND_DIR);
    calibrated = true;
  }
  Serial.printf("# calibration ............ %s\n", calibrated ? "loaded from flash" : "none yet - run 'w'");

  if (!smc.begin()) Serial.printf("# ERROR: %s link init failed\n", smc.name());
  Serial.printf("# SMC settings over %s (node 0x%02X):\n", smc.name(), SMC_NODE_ID);
  if (!smc.configureForBalancing()) Serial.println("# WARNING: SMC did not ACK everything - run 'w' for a full check");

  Serial.println("# commands: w guided setup | b catch | u swing-up | a <deg> [deg/s] arm to angle | j <deg> jog arm | x stop | p status | r live data");
  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
}

void loop() {
  if (saveCal) {
    saveCal = false;
    prefs.putFloat("down", rawDown);
    prefs.putFloat("dir", pendDir);
    prefs.putBool("cal", calibrated);
    prefs.putFloat("trim", trim);
  }
  String line;
  if (readLine(line) && line.length()) {
    char c = line[0];
    if (c == 'w') wizard();
    else if (c == 'c') { if (runAndWait(CALIB, 2000))
                           Serial.printf("# calibrate: %s (spread %.2f deg, theta %.1f)\n", resA < 1.0f ? "PASS" : "FAIL - pendulum moved", resA, tTheta / DEG); }
    else if (c == 'z') { reqZero = true; Serial.println("# arm zeroed"); }
    else if (line.startsWith("su")) {
      float a, b, d, e;
      int n = sscanf(line.c_str() + 2, "%f %f %f %f", &a, &b, &d, &e);
      if (n >= 1) suA = a;
      if (n >= 2) suEref = b;
      if (n >= 3) suKa = d;
      if (n >= 4) suKad = e;
      Serial.printf("# swing-up: A=%.0f EREF=%.2f KA=%.0f KAD=%.0f  (su <A> [EREF] [KA] [KAD])\n", suA, suEref, suKa, suKad);
    }
    else if (c == 'o') { float tdeg = 0; sscanf(line.c_str() + 1, "%f", &tdeg); trim = tdeg * DEG; saveCal = true;
                         Serial.printf("# upright trim set to %+.2f deg\n", tdeg); }
    else if (c == 't') { if (runAndWait(SIGNTEST, 2000))
                           Serial.printf("# sign test: dtheta %+.2f deg -> %s\n", resA, resA > 0 ? "PASS" : "WRONG: run 'w' to fix it automatically"); }
    else if (c == 'm') { if (runAndWait(MOVETEST, 3000))
                           Serial.printf("# motor test: peak %+.1f deg (want +30), end %+.1f deg\n", resA, resB); }
    else if (c == 'b') { request(ARMED); Serial.println("# ARMED: lift the pendulum SLOWLY to upright and LET GO the moment you see \"caught\" (x = stop)"); }
    else if (c == 'u') { request(SWINGUP); Serial.println("# SWING-UP started (x = stop)"); }
    else if (c == 'x') { request(IDLE); Serial.println("# stopped"); }
    else if (c == 'a' || c == 'j') {
      // a <deg> [deg/s] : move the arm to <deg> (0 = start position) while balancing
      // j <deg> [deg/s] : move the arm by <deg> from its current target
      // + = the direction the arm angle counts up (arm_cmd in 'r' / status lines)
      float d = 0, v = 0;
      int n = sscanf(line.c_str() + 1, "%f %f", &d, &v);
      if (n < 1) Serial.println("# usage: a <deg> [deg/s]   or   j <deg> [deg/s]   (only while balancing)");
      else if (mode != BALANCE) Serial.println("# a / j work while balancing - catch first with b or u");
      else {
        if (n >= 2) tgtSpeed = clampf(v, 5.0f, FUR_MOVE_SPEED_MAX_DEG_S);
        tgtDeg = d; tgtRel = (c == 'j'); tgtNew = true;
        Serial.printf("# arm %s %+.0f deg at %.0f deg/s\n", c == 'j' ? "jog" : "to", d, (float)tgtSpeed);
      }
    }
    else if (c == 's' && !line.startsWith("sp")) reqConfig = true;
    else if (c == 'r') { stream = !stream; Serial.printf("# live data %s  (theta_deg,alpha_deg,u,w,follow_deg,mode)\n", stream ? "ON" : "OFF"); }
    else if (c == 'd') {
      float ms;
      if (sscanf(line.c_str() + 1, "%f", &ms) == 1 && ms >= 0) { reqDelayMs = ms; Serial.printf("# delay compensation %.0f ms\n", ms); }
    }
    else if (line.startsWith("sp")) {
      float v;
      if (sscanf(line.c_str() + 2, "%f", &v) == 1 && v >= 0) {
        if (mode != IDLE) Serial.println("# stop first (x), then sp <deg/s>");
        else reqSpread = v;
      } else Serial.println("# sp <deg/s>: motor driver switches StealthChop->SpreadCycle above this speed (0 = always SpreadCycle)");
    }
    else if (c == 'f') {
      float hz;
      if (sscanf(line.c_str() + 1, "%f", &hz) == 1 && hz >= 5 && hz <= 200) thdLpfHz = hz;
      Serial.printf("# pendulum rate filter %.0f Hz  (f <Hz>, 5..200)\n", (float)thdLpfHz);
    }
    else if (c == 'n') {
      float hz, q;
      int n = sscanf(line.c_str() + 1, "%f %f", &hz, &q);
      if (n >= 1 && (hz == 0 || (hz >= 5 && hz <= 100))) notchHz = hz;
      if (n >= 2 && q >= 0.3f && q <= 10) notchQ = q;
      if (notchHz > 0) Serial.printf("# arm vibration notch %.1f Hz, Q %.1f  (n <Hz> [Q], n 0 = off)\n", (float)notchHz, (float)notchQ);
      else Serial.println("# arm vibration notch OFF  (n <Hz> [Q] to enable)");
    }
    else if (c == 'k') {
      float k[4];
      if (sscanf(line.c_str() + 1, "%f %f %f %f", &k[0], &k[1], &k[2], &k[3]) == 4) {
        memcpy(K, k, sizeof(K));
        Serial.printf("# K = %.3f %.3f %.3f %.3f\n", K[0], K[1], K[2], K[3]);
      }
    } else if (c == 'p') {
      const SmcTelemetry& t = smc.telemetry();
      Serial.printf("# mode=%s cal=%d dir=%+d trim=%+.2fdeg theta=%.1f alpha=%.1f delay=%.0fms K=%.1f %.1f %.1f %.1f loop=%uus\n",
                    MODE_NAME[mode], calibrated, (int)pendDir, trim / DEG, tTheta / DEG, tAlpha / DEG, pred.delayMs(),
                    K[0], K[1], K[2], K[3], (unsigned)tLoopUs);
      Serial.printf("# SMC: %s, loop=%s state=%u fault=%s pos=%.1f nacks=%u (last %s) txerr=%u\n",
                    millis() - smc.lastRxMs() < 300 ? "link OK" : "NO LINK",
                    t.loop_mode == SMC_LOOP_OPEN ? "OPEN" : "CLOSED", t.motion_state, smcResultName(t.fault_code),
                    t.position_deg, (unsigned)smc.nackCount(), smcResultName(smc.lastNackResult()), (unsigned)smc.txErrors());
      char dg[96]; smc.diag(dg, sizeof dg);
      if (dg[0]) Serial.printf("# %s, SMC uptime %lu s\n", dg, (unsigned long)(t.timestamp_ms / 1000));
    } else {
      Serial.println("# unknown command. w setup | b catch | u swing-up | x stop | p status | r live data");
    }
  }
  flushMsgs();

  // live view while catching / balancing / swinging up (10 lines per second)
  static uint32_t lastLive = 0;
  Mode mm = mode;
  if ((mm == ARMED || mm == BALANCE || mm == SWINGUP) && !stream && millis() - lastLive >= 100) {
    lastLive = millis();
    Serial.printf("%-7s t=%5.1fs  pend=%7.1f deg  pend_rate=%7.0f deg/s | arm_cmd=%7.1f deg  arm_smc=%7.1f deg  arm_speed=%6.0f deg/s  accel_cmd=%6.0f rad/s2\n",
                  MODE_NAME[mm], (millis() - recT0) / 1000.0f, tTheta / DEG, tThd / DEG, tAlpha / DEG, tSmcPos,
                  tW / DEG, tU);
  }
  // after a run ends: dump the last 4 s at 100 Hz
  if (recDump) {
    recDump = false;
    flushMsgs();
    int n = recCount, start = (recHead - n + REC_N) % REC_N;
    Serial.printf("\n# ---- RECORD of the last %.1f s (100 Hz). Copy from here to END RECORD and send it ----\n", n / 100.0f);
    Serial.println("t_ms,mode,pend_deg,pend_rate_dps,arm_cmd_deg,arm_smc_deg,arm_speed_dps,accel_cmd_rad_s2");
    for (int i = 0; i < n; i++) {
      const Rec& r = rec[(start + i) % REC_N];
      Serial.printf("%u,%s,%.2f,%.1f,%.1f,%.1f,%d,%d\n", r.t, MODE_NAME[r.m], r.th / 100.0f, r.thd / 10.0f,
                    r.al / 10.0f, r.sp / 10.0f, r.w, r.u);
      if ((i & 31) == 31) delay(2);
    }
    Serial.printf("# ---- END RECORD (delay comp %.0f ms, dir %+d) ----\n\n", pred.delayMs(), (int)pendDir);
  }

  static uint32_t lastT = 0;
  if (stream && millis() - lastT >= 1000 / TELEMETRY_HZ) {
    lastT = millis();
    Serial.printf("%.2f,%.2f,%.1f,%.2f,%.2f,%d\n", tTheta / DEG, tAlpha / DEG, tU, tW, tFollow, (int)mode);
  }
  delay(1);
}
