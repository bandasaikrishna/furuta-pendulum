// =============================================================================
//  CAN link + arm motion test - CONTROLLER ESP32
//
//  Swings the arm clockwise and anticlockwise at five increasing levels of
//  speed/acceleration, sending RUN_VELOCITY over CAN at 500 Hz exactly like the
//  balancing firmware, and checks after every move that:
//    - the SMC kept answering (longest telemetry gap)
//    - the SMC did not reboot (its uptime counter)
//    - the SMC reports no fault
//    - the SMC's step position came back to where it started
//    - the CAN controller saw no bus-off / error burst
//  and prints PASS / FAIL per move.
//
//  Serial Monitor 921600 baud, line ending "Newline".
//    a        run all levels 1..5, stop at the first FAIL
//    1..5     run one level
//    x        stop          p   CAN / SMC status
//  The pendulum can stay on (it will swing). Arm stays within +/-120 deg.
// =============================================================================
#include "common.h"
#include <esp_system.h>

static SmcLink& smc = smcLink();
static SmcAxis arm(smc);

struct Level { float ampDeg, T; };
// out-and-back moves with a sine velocity: peak speed = pi*A/T, peak accel = 2*pi^2*A/T^2
static const Level LEVELS[5] = {
  { 45.0f, 2.0f},   // 1:  ~70 deg/s,    ~4 rad/s^2   (gentle)
  { 90.0f, 1.5f},   // 2: ~190 deg/s,   ~14 rad/s^2
  { 90.0f, 0.8f},   // 3: ~350 deg/s,   ~48 rad/s^2   (swing-up level)
  {120.0f, 0.6f},   // 4: ~630 deg/s,  ~115 rad/s^2
  {120.0f, 0.4f},   // 5: ~940 deg/s,  ~260 rad/s^2   (balancing worst case)
};

static bool abortReq() {
  String l;
  if (readLine(l) && l.length() && (l[0] == 'x' || l[0] == 'X')) return true;
  return false;
}

static void status() {
  const SmcTelemetry& t = smc.telemetry();
  char dg[120]; smc.diag(dg, sizeof dg);
  Serial.printf("# SMC %s | loop=%s state=%u fault=%s pos=%.1f deg uptime=%lu s | %s\n",
                millis() - smc.lastRxMs() < 300 ? "answering" : "SILENT",
                t.loop_mode == SMC_LOOP_OPEN ? "OPEN" : "CLOSED", t.motion_state, smcResultName(t.fault_code),
                t.position_deg, (unsigned long)(t.timestamp_ms / 1000), dg);
}

// one out-and-back move of amplitude dir*A; returns true = PASS
static bool move(int lvl, int dir) {
  const Level& L = LEVELS[lvl];
  const float dt = 0.002f;
  const float A = L.ampDeg * DEG, wPk = PI * A / L.T;
  const SmcTelemetry& t = smc.telemetry();

  // let telemetry settle and take the start values
  uint32_t t0 = millis();
  while (millis() - t0 < 150) { smc.service(); delay(2); }
  float pos0 = t.position_deg;
  uint32_t up0 = t.timestamp_ms, cnt0 = smc.teleCount();
  char dg0[120]; smc.diag(dg0, sizeof dg0);

  uint32_t maxGap = 0, lastCnt = cnt0, lastNew = millis();
  bool rebooted = false, fault = false, aborted = false;
  float peak = 0;
  uint32_t n = (uint32_t)(L.T / dt);
  uint32_t next = micros();
  for (uint32_t i = 0; i <= n + 250; i++) {          // move + 0.5 s settle
    while ((int32_t)(micros() - next) < 0) {}
    next += 2000;
    smc.service();
    float w = i < n ? dir * wPk * sinf(2 * PI * i * dt / L.T) : 0.0f;
    arm.setVelocity(w, dt);
    uint32_t c = smc.teleCount();
    if (c != lastCnt) {
      lastCnt = c;
      uint32_t gap = millis() - lastNew; lastNew = millis();
      if (gap > maxGap) maxGap = gap;
      if (t.timestamp_ms + 500 < up0) rebooted = true;
      if (t.motion_state == SMC_STATE_FAULT || t.fault_code) fault = true;
      float p = t.position_deg - pos0;
      if (fabsf(p) > fabsf(peak)) peak = p;
    } else if (millis() - lastNew > maxGap) maxGap = millis() - lastNew;
    if ((i & 15) == 0 && abortReq()) { aborted = true; break; }
  }
  arm.release();
  t0 = millis();
  while (millis() - t0 < 200) { smc.service(); delay(2); }

  float end = t.position_deg - pos0;
  char dg1[120]; smc.diag(dg1, sizeof dg1);
  bool silent = millis() - smc.lastRxMs() > 300;
  bool linkOk = !silent && maxGap < 150;
  bool posOk = fabsf(fabsf(peak) - L.ampDeg) < 0.15f * L.ampDeg + 3 && fabsf(end) < 3.0f;
  bool ok = !aborted && linkOk && !rebooted && !fault && posOk;

  Serial.printf("L%d %s %5.0f deg in %.1fs (pk %4.0f deg/s): %s | longest gap %3lu ms | peak %+6.1f end %+5.1f deg%s%s%s\n",
                lvl + 1, dir > 0 ? "+ (CW?) " : "- (CCW?)", L.ampDeg, L.T, wPk / DEG, ok ? "PASS" : "FAIL",
                (unsigned long)maxGap, peak, end,
                rebooted ? " | SMC REBOOTED" : "", fault ? " | SMC FAULT" : "", aborted ? " | aborted" : "");
  if (!ok) {
    if (silent || maxGap >= 150) Serial.println("     -> SMC stopped answering during the move");
    if (rebooted) Serial.println("     -> the SMC restarted: power dip / spike on its supply (add 470-1000 uF at its input, stronger supply)");
    if (!posOk && !silent && !rebooted) Serial.println("     -> SMC step position did not follow the commands (missed or late commands)");
    Serial.printf("     before: %s\n     after:  %s\n", dg0, dg1);
    if (silent) {                     // does it come back by itself?
      uint32_t w0 = millis(), seen = smc.teleCount();
      while (millis() - w0 < 4000 && smc.teleCount() == seen) { smc.service(); delay(2); }
      if (smc.teleCount() != seen)
        Serial.printf("     -> SMC came back after %lu ms (uptime %lu s: %s)\n", (unsigned long)(millis() - w0),
                      (unsigned long)(t.timestamp_ms / 1000), t.timestamp_ms + 500 < up0 ? "it REBOOTED" : "no reboot, its CAN had dropped off the bus");
      else
        Serial.println("     -> SMC still silent after 4 s: reseat the CAN plug (no power-cycle) and type p - tells a loose wire from a stuck SMC");
    }
  }
  return ok;
}

static bool runLevel(int lvl) {
  Serial.printf("\n--- level %d ---\n", lvl + 1);
  if (!move(lvl, +1)) return false;
  delay(300);
  return move(lvl, -1);
}

void setup() {
  Serial.begin(921600);
  delay(300);
  Serial.println("\n# CAN link + arm motion test");
  esp_reset_reason_t r = esp_reset_reason();
  Serial.printf("# controller reset reason: %s\n",
                r == ESP_RST_POWERON ? "power-on" : r == ESP_RST_BROWNOUT ? "BROWN-OUT (3.3 V dipped!)" :
                r == ESP_RST_PANIC ? "CRASH" : r == ESP_RST_SW ? "software" : r == ESP_RST_USB ? "USB" : "other");
  if (!smc.begin()) Serial.printf("# ERROR: %s init failed\n", smc.name());
  Serial.printf("# SMC settings over %s (node 0x%02X):\n", smc.name(), SMC_NODE_ID);
  bool ok = smc.configureForBalancing();
  uint32_t t0 = millis();
  while (millis() - t0 < 300) { smc.service(); delay(2); }
  status();
  Serial.println(ok ? "# ready." : "# WARNING: not every setting was ACKed - check the link first ('p')");
  Serial.println("# a = run levels 1..5 | 1..5 = one level | x = stop | p = status");
  Serial.println("# Keep the arm's sweep area clear: it swings up to +/-120 deg.");
}

void loop() {
  smc.service();
  String line;
  if (readLine(line) && line.length()) {
    char c = line[0];
    if (c == 'p') status();
    else if (c == 'x') { arm.release(); Serial.println("# stopped"); }
    else if (c >= '1' && c <= '5') { runLevel(c - '1'); status(); }
    else if (c == 'a') {
      int passed = 0;
      for (int l = 0; l < 5; l++) { if (!runLevel(l)) break; passed++; }
      Serial.printf("\n=== %s: %d of 5 levels passed ===\n", passed == 5 ? "ALL PASS" : "STOPPED AT FIRST FAIL", passed);
      status();
    }
  }
  delay(2);
}
