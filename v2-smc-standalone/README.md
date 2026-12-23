# v2: SMC standalone

The same Furuta pendulum, run by **one SMC board and nothing else**. The board rides on the arm, its built-in AS5600L reads the pendulum magnet, and it runs the sensing, the LQR balance, the swing-up and the motor driver by itself at 500 Hz. No ESP32-S3, no CAN, no external encoder.

It runs from a battery and is controlled from a **phone or tablet through a web page served by the SMC itself**: the board makes its own WiFi hotspot, so no router, no PC, no app and no bridge server are needed.

**Firmware download:** [latest release](https://github.com/bandasaikrishna/furuta-pendulum/releases/latest) → `SMC_Furuta_fw_v1.2.5.bin`, flashed with the SMC app.

```
v2-smc-standalone/
  firmware/SMC_Furuta/       Arduino sketch (open SMC_Furuta.ino)
  web/index.html             phone control page (also embedded in the firmware)
  tools/furuta_plotter.py    live plotter + command console (WiFi or USB)
  cad/                       all printed parts (STEP, STL) + arm preview
```

## Build

All printed parts are in `cad/` (STL to print, STEP to edit). Only the arm differs from [v1](../v1-esp32s3-plus-smc/): `furuta_arm_smc` carries the SMC board. The base, column, column top, motor cage, pendulum beam, printed shaft and magnet cap are the same as v1 (`furuta_base_modified` and `furuta_magnet_cap_modified` are alternative versions); print and assemble them as in the [v1 README](../v1-esp32s3-plus-smc/).

- Mount the SMC board on the arm, upright, with its AS5600L facing the pendulum magnet across a **1.5 mm** air gap.
- Power: the board's normal 9–27 V input, from a bench supply or a battery pack.

<p align="center"><img src="cad/furuta_arm_smc_preview.png" width="480" alt="SMC arm"></p>

The firmware is a new sketch. It reuses unchanged copies of these stock SMC files: the drivers, `Config.h`, `smc_protocol.h`, `ConfigStore`, `StatusLed.h`.

---

## 1. Flash it (USB, once)

1. In the **SMC app → Firmware page → Update mode**, choose `SMC_Furuta_fw_v1.2.5.bin` from the [latest release](https://github.com/bandasaikrishna/furuta-pendulum/releases/latest) and flash it, the same way you flash the stock firmware.
   - Update mode keeps the board's saved settings, including the **WiFi network** you set up with the stock firmware. So the board joins your WiFi as soon as it boots.
   - The image identifies itself as `SMC-FW-VERSION:1.4.0-furuta-1.2.5`.
2. Or build it yourself in the Arduino IDE:
   - Open `firmware/SMC_Furuta/SMC_Furuta.ino` with the **same board settings as the stock SMC firmware**: ESP32-S3-USB-OTG, USB Mode "Hardware CDC and JTAG", Partition "Default".
   - You need the same libraries: FastAccelStepper **1.3.4** (the version the stock firmware uses; do not update to 2.x) and TMCStepper.
   - Then use Upload, or Sketch → Export Compiled Binary to get the image for the SMC app.

**Later updates can go over WiFi:** in the Arduino IDE, choose Tools → Port → network port **smc-furuta**. If you set a WiFi token in the SMC app, the IDE asks for it as the password. The motor stops while an update runs.

**Back to stock:** flash the stock `SMC_fw_v1.4.0.bin` in the SMC app (Update mode) as usual. The stock SMC app's WiFi/USB binary protocol is **not** available while this firmware is on the board.

---

## 2. Connect over WiFi

When the board boots, the USB serial output prints its address, for example `# WiFi connected: 192.168.1.57`.

**If it can't join within 20 s**, or no network was ever set:
- It opens its own access point **SMC-Furuta-XXXX**, password **furuta123**, address **192.168.4.1**.
- Connect your PC to that network instead.
- To change the network: `wifi <ssid> <password>`. Put the SSID in quotes if it has spaces. The setting is saved, and the stock firmware uses the same one.

**Ways in:**

| What | How |
|---|---|
| Live plot + commands | `python tools/furuta_plotter.py` → pick WiFi + address (or USB + port) → Connect. **Board WiFi...** sets the board's network, **Driver...** the motor driver; **Disconnect** stops the motor and closes the link. |
| Commands only | PuTTY → Connection type **Telnet**, host = board IP, port **23** (or `telnet <ip> 23`) |
| USB (first setup / no WiFi) | Arduino Serial Monitor, any baud, "Newline"; or the plotter with USB |

Plotter setup: `pip install pyserial pyqtgraph PyQt5`.
- The first time, Windows asks whether Python may use the network. Allow it on **private** networks, or no live data arrives (the data comes over UDP 4210).
- Every message and every data sample is saved under `logs/`.
- The data log is `furuta_<date>_<time>_data.csv`, with columns: board time, pendulum angle, arm angle, command, arm speed, pendulum rate, arm step count, mode.

**USB vs WiFi.** Everything works the same over both:
- If both are connected, output goes to both.
- Only one WiFi console client is connected at a time. A new connection takes over.

So you can do the setup with the cable on, then unplug it, connect over WiFi and carry on.

---

## Phone / browser control

The board serves its own control page. On a phone or PC on the same WiFi, open **http://smc-furuta.local** (or the board's IP address, printed on USB and shown by `wifi`). With the board on its own hotspot (*SMC-Furuta-XXXX*, password `furuta123`), join that network and open **http://192.168.4.1**. No app, no laptop needed: fine for battery-powered demos.

- **Pendulum view (main):** the pendulum seen from the side, large, with a fading trail of its swing, the angle, and the swing size over the last 2 s. It is played back smoothly from 50 Hz samples (about 0.15 s behind live).
- **Arm dial:** drag the orange knob around the circle. While balancing the arm follows (`a <deg> <speed>`); when stopped it positions the arm (`pos`, motor holds until STOP). Targets stay within `move_limit` (±120 deg); the red arc marks the cable limit.
- **Buttons:** Swing up (`u`), Catch (`b`), −15° / Centre / +15°, **STOP** (`x`). Slider = arm speed for the moves.
- **Console & settings:** the board's messages, and a box for any console command (`p`, `params`, `set …`, `save`, even the setup `w`: an empty line = Enter).
- The page works alongside the plotter and telnet. It has no password of its own: on your home WiFi anyone on that network can open it; on the board's hotspot the WiFi password protects it.
- Page source: `web/index.html` (opened directly from disk it runs a demo without a board). The firmware carries a copy in `firmware/SMC_Furuta/WebPage.h`.

## Motor driver

The firmware uses the driver module saved on the board (TMC2209 by default). To change it: `driver tmc2209`, `driver tmc5160` or `driver a4988` (console, telnet, or **Driver...** in the plotter); `driver` alone shows what is in use. The setting is saved in the same place as the SMC app's driver setting, so both firmwares agree, and the board reboots to load it (a running balance is stopped).

- **A4988:** no UART, so `current_ma` is ignored - set the current with the driver's potentiometer; microsteps up to 16; no StealthChop.
- The tuned defaults were made with a TMC2209; other drivers may need the notch and gains retuned.

## 3. First run

1. Type `w` to run the guided setup. It checks, in order:
   - motor driver
   - magnet
   - sensor noise
   - hanging calibration
   - arm zero
   - motor test (±30°)
   - sign test (the pendulum direction is flipped automatically if needed)

   The calibration is saved and reloads at power-up.
2. `b`: catch test. Lift the pendulum slowly to upright. The controller takes over within `catch_deg` (12°).
3. `u`: swing-up from hanging, then balance.
4. `pos <deg> [deg/s]` (while stopped) drives the arm to an angle in plain positioning mode, e.g. `pos 90`, `pos -90`, `pos 0`, so you can compare the real arm with the step count. The motor holds until `x`.
5. `a <deg> [deg/s]` moves the arm while it balances. `j <deg>` jogs it. `x` stops.

If step 3 (sensor noise) fails, type `mag`. It measures the AS5600 for 2 s twice (WiFi normal, WiFi transmitter turned down) and reports field strength (AGC, magnitude), slow movement vs sensor noise, and a verdict.

If step 6 (motor test) fails, type `motor`. It checks the enable line and status as the TMC2209 itself reports them, whether the driver counts the step pulses (its microstep counter), and velocity mode, then gives a verdict.

After every run, the last 4 s are printed as a record at 100 Hz. `rec` prints it again.

## 4. Tuning (live, over WiFi)

**Start with `lag`** (pendulum hanging still): the arm shakes twice and the board measures how late and how strongly the pendulum really reacts to the arm. `lag apply` then sets `delay_ms`, `arm_eff` and LQR gains computed for that strength (same weights as v1). `save` keeps them.


Every value is a named parameter:

```
params            list all (with ranges)       params su    only the swing-up ones
set k2 -320       change it now                get k2       value, default, range
save              keep everything in flash     defaults     factory values (then save)
```

The v1 shortcuts still work:
- `k <k0> <k1> <k2> <k3>`
- `d <delay_ms>`
- `f <lpf Hz>`
- `n <notch Hz> [Q]`
- `su <A> [EREF] [KA] [KAD]`
- `sp <deg/s>`

Changes apply on the next control tick, even while it balances. A few only change while stopped, because they re-set the motor: `microsteps`, `motor_dir`, `plan_ms`. `save` and `defaults` also need a stop, because writing flash pauses the CPU briefly.

The values that matter most on the new arm:

| Parameter | Default | What it does |
|---|---|---|
| `k0..k3` | -12.62 -9.01 -273.7 -38.09 | Balance LQR. The arm now carries the board, so its inertia changed. The v1 gains are a starting point. |
| `delay_ms` | 15 | Command→motion delay the predictor compensates. v1 needed 35 ms over CAN. With the board doing everything it should be lower. Try 10–25 while watching the pendulum trace. |
| `notch_hz` / `notch_q` | 10 / 0.8 | Notch at the arm's vibration frequency. The heavier arm will ring at a different frequency: look for the buzz in the command plot and move the notch onto it (0 = off). |
| `thd_lpf_hz` | 20 | Pendulum-rate filter. |
| `catch_deg`, `fall_deg`, `arm_limit` | 8, 45, 150 | Catch window, give-up angle, cable safety. |
| `su_*` | v1 values | Swing-up: pumping strength, energy target, catch window, retries. |
| `current_ma`, `spread_dps`, `plan_ms` | 1000, 0, 8 | Motor current, StealthChop→SpreadCycle switch (0 = StealthChop always), how far ahead steps are queued (try 4–6 once it works: less delay). |
| `step_mode` | 1 | 1 = the steps for each 2 ms slot are queued directly (timed moves); 0 = the library's speed ramp (v1.0.0–v1.0.8 behaviour). |
| `enc_sf`, `enc_fth`, `enc_glitch` | 4, 0, 0.6 | AS5600 filter (2/4/8/16x), its fast filter (0 = off), firmware spike filter [deg] (0 = off). |
| `tele_hz` | 50 | WiFi data rate (up to 500). |

`p` shows the status: mode, angles, loop time, I2C errors, driver state, WiFi.

---

## Why there is more than the LQR gains

The balance gains `k0..k3` come only from the LQR weights (Q and R) and the pendulum model. LQR assumes an ideal rig: exact angles and rates, a motor that moves the instant it is told, a rigid arm and a perfectly known upright. The other parameters close the gap between that model and the real hardware. A PID controller would need the same blocks, and every real control system has them in some form.

| Block | Parameters | Real-world problem it handles |
|---|---|---|
| Rate filter | `thd_lpf_hz` | The pendulum rate is the derivative of the measured angle, which amplifies sensor noise. The filter keeps that noise out of the motor command. |
| Delay predictor | `delay_ms`, `arm_eff` | The arm reacts a little late (step queue, driver, motor). The controller predicts the state that far ahead and acts on where the pendulum will be. `arm_eff` is how strongly the real arm moves the pendulum compared with the model. |
| Notch filter | `notch_hz`, `notch_q` | The arm with the board on it rings at about 10 Hz. Without the notch the controller feeds that vibration back and the rig buzzes. |
| Upright trim | `trim_tau`, `arm_hold_ki` | The sensor's zero is never exactly vertical and the tower may tilt slightly. The controller learns the true balance point; without it the arm drifts to one side. |
| Catch gains (gain scheduling) | `kc0..kc3` | Right after a swing-up catch the pendulum is still far from the calm upright the model assumes. Separate gains run for the first 1 s, blend into `k` by 1.5 s. |
| Limits | `u_max`, `w_max`, `arm_limit`, `move_limit`, `catch_deg`, `fall_deg` | What the motor can really do, the cable length, when to start balancing and when to give up safely. |
| Swing-up | `su_*` | LQR only works near upright. Energy pumping brings the pendulum there from hanging. |
| Motor and sensor | `current_ma`, `microsteps`, `plan_ms`, `step_mode`, `enc_*` | Settings of the actuator and the sensor themselves. |

## Notes

- **WiFi vs USB tuning.** WiFi works for all commands and tuning, so the USB cable (and its drag on the arm) is only needed for the first flash.
  - The control loop does not depend on WiFi. If the link drops, the pendulum keeps balancing, and `x` works again once you reconnect.
- **Lost steps can't be detected.** There is no encoder on the motor in this build, because the SMC's AS5600 reads the pendulum. The arm angle is the integrated command, kept in step with the driver's step count. If the motor skips steps, the arm drifts.
  - If you turn the arm by hand while it is released, centre it and send `z` before the next run.
- The pendulum direction and the hanging angle come from the setup (`w`), so the board's mounting orientation doesn't matter.
- Settings are stored in the board's flash:
  - parameters in `furutap`
  - calibration in `furuta`
  - WiFi (shared with the stock firmware) in `smcwifi`

## Firmware changes

- **v1.2.5** — phone page draws the pendulum relative to the learned upright trim, so a balanced pendulum shows straight up (jittering around 0°) instead of tilted by the trim. Display only; the console `p` and the plotter still show the raw sensor angle.
- **v1.2.4** — hang fix: the phone page is served by a small non-blocking web server (the Arduino WebServer could wait up to 5 s on a quiet phone connection and freeze the telnet console and UDP data meanwhile); the page polls 5×/s instead of 10×/s and plays the motion 350 ms behind live; `tele_hz` default 100 → 50; the Mirror switches moved to the bottom of the page.
- **v1.2.3** — phone page: "Mirror pendulum" and "Mirror arm" switches (under the pendulum view) flip the drawing, the numbers and the knob/±15° buttons to match the side you watch from. Display only: the board and the control are unchanged; the choice is remembered on each phone.
- **v1.2.2** — `driver` command: choose TMC2209 / TMC5160 / A4988 from the Furuta firmware (saved, shared with the stock firmware, reboots to load); the plotter adds a Driver... button.
- **v1.2.1** — phone page: large pendulum view with swing trail as the main display, compact arm dial; the board sends 50 Hz pendulum / arm samples with each update for smooth playback.
- **v1.2.0** — phone / browser control page served by the board on port 80 (http://smc-furuta.local): touch arm dial, swing-up / catch / stop, speed, console. Uses the web server built into the ESP32 core (no new library).
- **v1.1.1** — quieter balance gains: k = -12.62 -9.01 -273.7 -38.09 (LQR with 4x arm-acceleration cost and 4x arm-angle weight: smoother than v1, holds the arm as firmly); pendulum-rate filter 20 Hz; notch 10 Hz / Q 0.8. Tip: level the tower - a tilted motor axis makes the arm wander.
- **v1.1.0** — defaults are the values tuned on the SMC-on-arm rig (21 Dec 2026): notch 11 Hz / Q 0.8, delay 15 ms, catch gains = balance gains (kc -12.62 -10.23 -292.4 -40.72), swing-up catch window 20 deg and max energy 1.0, motor current 1000 mA (600 mA was too weak). A new board only needs the guided setup `w`.
- **v1.0.14** — swing-up catches only while the arm is within `su_arm_win` (70 deg) of the swing centre, so retries no longer try to catch near the cable limit.
- **v1.0.13** — at the catch the arm reference starts where the arm is (then glides to the centre) instead of jumping to 0; `b` / `u` refuse to start with the arm more than 45 deg off centre; STOP messages say `pos 0` then `x`.
- **v1.0.12** — catch windows centred on the learned upright (trim) instead of the 180 deg mark; `catch_deg` default 8; `lag` no longer reports the step-count based (unreliable) line.
- **v1.0.11** — control loop no longer runs missed cycles back-to-back after a hold-up (made the arm command run ahead of real time); driver polling 10 Hz; `lag` / `lag apply` measure the real delay and arm strength and set delay + gains; `arm_eff` setting.
- **v1.0.10** — sign test reads the pendulum's first clear reaction within 200 ms (not exactly at 60 ms) and reports the arm kick; tells a dragged pendulum from an arm that did not move.
- **v1.0.9** — arm motion streamed as exact steps per 2 ms slot (library timed moves) instead of the library's speed ramp; `step_mode` setting to switch back.
- **v1.0.8** — built with FastAccelStepper 1.3.4, the same version as the stock firmware (v1.0.0–v1.0.7 were built with 2.0.2).
- **v1.0.7** — step planning runs inside the 500 Hz control loop (the library's own planner task is parked), so speed changes can't collide with it; console-side motor commands take a lock.
- **v1.0.6** — speed commands sent with the stock firmware's exact call sequence; `pos <deg>` arm positioning command; `motor` verdict fixed (driver step counter wraps at 1024).
- **v1.0.5** — setup step 3 judges sensor noise (rms) and slow movement separately over 2 s instead of peak-to-peak; hanging calibration tolerance 1.5 deg.
- **v1.0.4** — `motor` motor / driver diagnosis command.
- **v1.0.3** — pendulum sensor: quieter AS5600 setting (filter 4x, fast filter off) and a spike filter for single bad readings; `mag` reports spikes; settings `enc_sf`, `enc_fth`, `enc_glitch`.
- **v1.0.2** — ignores G-code probes (e.g. `M105` from Cura / 3D-printer software scanning COM ports).
- **v1.0.1** — `mag` magnet / sensor diagnosis command.
- **v1.0.0** — first standalone release.
