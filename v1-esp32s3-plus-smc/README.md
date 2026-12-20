# v1: ESP32-S3 + SMC board (LQR over CAN)

The version shown in the video. An **ESP32-S3** does all the sensing and control; the **SMC board runs its standard firmware** and is used as a smart motor driver that takes velocity commands over CAN.

```
  AS5600 on the arm --I2C--> [ESP32-S3 controller] ==CAN 500 kbit/s==> [SMC board] --> NEMA17 --> arm
  (pendulum angle)            LQR + swing-up        RUN_VELOCITY       (standard
                              500 Hz                every 2 ms          firmware)
                                                  <== ACK + telemetry 50 Hz ==
```

<p align="center"><img src="../docs/live_demo_plotter.jpg" width="720" alt="Live demo with the plotter"></p>

| Folder | What |
|---|---|
| `firmware/` | Controller firmware, PlatformIO (`furuta` and `can_arm_test` environments). Master copy of the code. |
| `arduino/furuta/` | The same controller as an Arduino IDE sketch |
| `arduino/can_arm_test/` | Bring-up test: CAN link + arm motion at increasing speeds, PASS/FAIL per move |
| `arduino/as5600_can_test/` | Bring-up test: AS5600 magnet check + SMC CAN telemetry, jog the motor |
| `tools/live_plotter.py` | PC live plot of pendulum angle, arm angle and motor command, with a command box |
| `tools/make_arduino_sketch.py` | Copies `firmware/src` into the Arduino sketches after you change the firmware |
| `sim/design_and_sim.py` | LQR design and nonlinear simulation with command latency; prints the gains for `config.h` |
| `cad/` | CadQuery source (`smc_parts.py`), `stl/`, `step/`, assembly previews |

---

## 1. Parts

**Electronics**
- SMC stepper motor controller board (CAN node id `0x0A`), firmware 1.4 or later recommended (see section 6)
- NEMA17 stepper motor
- ESP32-S3 dev board (ESP32-S3-DevKitC-1 or similar)
- SN65HVD230 CAN transceiver module
- AS5600 breakout, the common 23×23 mm board with the chip in the centre and 4 holes on a 17×17 mm square
- 6×2.5 mm **diametric** neodymium magnet
- 12–24 V power supply for the SMC; the ESP32-S3 runs from USB or a 5 V buck
- Soft, thin 4-wire cable (silicone or ribbon) for the AS5600 on the rotating arm

**Mechanical**
- 2× 625ZZ bearings (5×16×5 mm)
- 3× M4×12 screws + nuts (pendulum tip weight)
- M3 screws: M3×8 self-tapping (AS5600 board, column joints, motor), 2× M3×8 (shaft to beam), M3 set screw + nut (arm hub), M3×4 grub screw (magnet cap)
- CA glue (magnet into the cap)

## 2. Printed parts

PLA or PETG, 0.2 mm layers, 4 walls, 30–40 % gyroid. M3 screws go into 2.8 mm holes (self-tapping) unless noted.

| Part | Qty | Notes |
|---|---|---|
| `furuta_base` | 1 | 180×180 mm, flat. Clamp it to the table. Power cable exits through the slot. `furuta_base_modified` is an alternative version of the base. |
| `furuta_column` | 1 | Hollow, so cables run inside. **Print upside down** (column top on the bed, spigot up). Joined with 4 M3 per joint. |
| `furuta_column_top` | 1 | Spigot down. Has a shelf for the controller (5×7 cm perfboard). |
| `furuta_motor_cage` | 1 | **Print upside down** (plate on the bed). The motor hangs shaft-up under the plate, 4× M3 into the motor face. Open sides give access to the SMC. |
| `furuta_arm` | 1 | Flat as modelled. Teardrop bearing bores, so no supports. M3 set screw + nut onto the motor shaft's D-flat. |
| `furuta_pend_beam` | 1 | The printed pendulum beam. Flat, square pocket up, 4 walls, 40 % infill. 246 mm long: print diagonally on a 220 mm bed. |
| `furuta_pend_shaft_625_d470 / d480 / d490` | 1 | Printed shaft for the 625ZZ bearings, in three pin diameters because printed pins come out oversize. Print all three (about 15 min each) upright, flange on the bed, 100 % infill, and use the one that slides through a bearing by hand with light friction. **Never force it.** |
| `furuta_magnet_cap` | 1 | Print boss-down. Holds the magnet; locks onto the shaft flat with an M3×4 grub screw. `furuta_magnet_cap_modified` is an alternative version of the same size. |

To change dimensions (motor, pendulum length, stand height), edit the parameters at the top of `cad/smc_parts.py` and run `python smc_parts.py` (needs `pip install cadquery`). `python preview.py` re-checks the assemblies for collisions.

## 3. Assembly

See `cad/furuta_assembly.png`, `cad/furuta_joint_section.png` and `cad/furuta_as5600_mount.png`.

1. Stack base → column → column top → motor cage. Mount the motor shaft-up under the cage plate and the SMC board on the motor's back.
2. Fit the arm on the motor shaft (set screw + nut onto the D-flat).
3. Push both 625ZZ bearings into the arm housing, one from each end. The pockets are Ø16.4, so they go in by hand.
4. **AS5600:** solder the headers with the long pins out of the back (the side opposite the chip). Mount the board turned 90° so the header rows are vertical: the pins pass through the two slots in the arm wall. Fix it with 4× M3×8 self-tapping screws. A lip on three sides centres the chip on the pendulum axis. Tie **DIR** to GND.
5. Screw the chosen `furuta_pend_shaft_625_d*` onto the pendulum beam with 2× M3×8, and put the 3× M4×12 + nuts in the tip pad.
6. Glue the magnet into the magnet cap. Drop the cap into the sensor bay from above, between the chip and the inner bearing.
7. Slide the shaft in from the outside, through both bearings and into the cap's bore.
8. Push the cap back against the inner bearing with a strip of paper (~0.1 mm) between them as a spacer. Turn the shaft so the cap's screw hole points up, tighten the M3×4 grub screw onto the shaft flat, then pull the paper out. The magnet now sits about 1.5 mm from the chip.
9. **Spin test:** with the pendulum horizontal and released, it should swing for 20 s or more. If it stops within a few swings, something is rubbing.
10. **Period check:** let it hang and time 10 small swings. One swing should take about 0.87–0.90 s, which matches the controller tuning. If yours is well outside that, measure your build, update `sim/design_and_sim.py` and recompute the gains (section 7).

## 4. Wiring

| ESP32-S3 | Connects to |
|---|---|
| GPIO10 (`PIN_CAN_TX`) | SN65HVD230 **TXD** (CTX) |
| GPIO11 (`PIN_CAN_RX`) | SN65HVD230 **RXD** (CRX) |
| 3V3 / GND | SN65HVD230 3V3 / GND |
| SN65HVD230 **CANH / CANL** | SMC CAN header **CANH / CANL** (twisted pair, H to H and L to L) |
| GND | SMC GND (**a common ground is required**) |
| GPIO8 (SDA) / GPIO9 (SCL) | AS5600 **SDA / SCL** |
| 3V3 / GND | AS5600 **VCC / GND**. AS5600 **DIR** to GND; leave OUT and GPO unconnected. |

- **CAN:** 500 kbit/s, SMC node id `0x0A`. 120 Ω across CANH/CANL at each end of the bus (one at the SN65HVD230, one at the SMC; many modules already have one). Power off, CANH to CANL should measure about 60 Ω.
- **AS5600:** 3.3 V only. If it isn't detected, add 4.7 kΩ pull-ups from SDA and SCL to 3.3 V. Keep the wires short and twist SDA/SCL with GND.
- **The AS5600 rides on the rotating arm:** leave a loose loop of soft cable long enough for the arm to swing ±150°. The controller stops the motor beyond that (`FUR_ARM_LIMIT_DEG`), so the cable can't wind up.
- **Power:** SMC from 12–24 V. ESP32-S3 from USB or a 5 V buck from the same supply.

Pins, node id and all tuning values are in `firmware/src/config.h` (and the copy in each Arduino sketch folder).

## 5. Flashing

**Arduino IDE:** install the ESP32 board package (esp32 core 3.x). Open `arduino/furuta/furuta.ino`, board **ESP32S3 Dev Module**, **USB CDC On Boot: Enabled**, upload. Serial Monitor at **921600** baud, line ending "Newline".

**PlatformIO:**
```
cd firmware
pio run -e furuta -t upload
pio device monitor
```

`firmware/src` is the master copy. After changing it, run `python tools/make_arduino_sketch.py` to refresh the Arduino sketches.

**Optional bring-up tests** (flash, check, then flash the controller):
- `arduino/as5600_can_test`: magnet status (OK / too weak / too strong), SMC telemetry over CAN, `j` jogs the motor. Serial at 115200.
- `arduino/can_arm_test` (or `pio run -e can_arm_test -t upload`): swings the arm at five increasing speed/acceleration levels and prints PASS/FAIL per move (link, faults, step position).

## 6. First run

At boot the controller prints an ACK for each SMC setting. Any `FAILED` means a link problem (wiring, termination, common GND, node id, SMC not powered); send `s` to retry.

The controller only changes SMC settings **in RAM**, nothing is saved to the SMC's flash, so rebooting the SMC restores your normal configuration:

| Sent at startup | Why |
|---|---|
| Open loop | The closed-loop velocity supervisor would boost current and abort runs when the speed changes hundreds of times a second |
| Kinematics 1:1, 200 steps, 16 µsteps | Direct drive |
| Acceleration 60,000 deg/s² | The SMC's own ramp must not filter the controller's commands |
| Current 1200 mA | Balancing current |
| SpreadCycle always | StealthChop loses torque under fast load changes |
| Telemetry 50 Hz | The controller watches the SMC's following error (lost steps), faults and link health |
| Command watchdog 100 ms (fw ≥ 1.4) | The SMC stops by itself if commands stop. On older firmware there is no watchdog: keep a power switch within reach. |

Then:

1. Type **`w`** for the guided setup. It checks, with PASS/FAIL and a hint for each: CAN link, open loop, no SMC fault, AS5600 magnet, steady reading, hanging calibration, arm zero, motor test (arm swings 30° and back), and the direction (sign) test, which it fixes automatically. The calibration is saved and reloads at power-up.
2. **`b`** = catch: lift the pendulum slowly by hand; the controller takes over near upright. Try this first.
3. **`u`** = swing-up from hanging.
4. **`x`** stops at any time.

### Commands

| Command | What |
|---|---|
| `w` | Guided setup (all checks + calibration) |
| `b` | Catch mode: lift the pendulum to upright by hand |
| `u` | Swing-up from hanging, then balance |
| `x` | Stop |
| `a <deg> [deg/s]` | While balancing: move the arm to an angle (0 = start position), e.g. `a 60`, `a 0 10` |
| `j <deg> [deg/s]` | While balancing: jog the arm by an angle, e.g. `j 20`, `j -30` |
| `r` | Live data stream on/off (`theta_deg, alpha_deg, u, w, follow_deg, mode`) |
| `p` | Status: mode, calibration, gains, delay, SMC link and fault |
| `z` | Zero the arm here |
| `c` / `t` / `m` | Calibrate hanging / sign test / motor test (also part of `w`) |
| `o <deg>` | Upright trim |
| `k a b c d` | Set the LQR gains live |
| `d <ms>` | Delay compensation (default 35 ms, `d 0` = off) |
| `f <Hz>` | Pendulum-rate filter |
| `n <Hz> [Q]` | Notch on the balance command at the arm's vibration (`n 0` = off) |
| `su <A> [EREF] [KA] [KAD]` | Swing-up tuning |
| `sp <deg/s>` | Driver StealthChop → SpreadCycle threshold (0 = always SpreadCycle) |
| `s` | Re-send the SMC settings |

## 7. Live plotter

```
pip install pyserial pyqtgraph PyQt5
python tools/live_plotter.py --list            # show serial ports
python tools/live_plotter.py --port COM5
```

Plots the pendulum angle, arm angle and motor command in real time, with a command box at the bottom (`b`, `u`, `x`, `a 90`, `j -45`, ...). Close the Arduino Serial Monitor first: only one program can hold the port. Every line is also logged to `tools/logs/`. Options: `--window 6` (seconds shown), `--upright 15` (pendulum zoom), `--light` (white background).

## 8. Tuning

- The gains in `config.h` (`FUR_K`) come from `sim/design_and_sim.py`. For your own build, measure it, edit the parameters at the top of the script, run it (`pip install numpy scipy matplotlib`), and paste the printed gains into `config.h`. The simulation includes the command → motion latency.
- `k a b c d` tries gains live; `d <ms>` changes the delay compensation live.
- **Delay compensation:** a command takes roughly 15–35 ms to become motion. The controller pushes the measured pendulum angle and rate forward by this delay. Under-estimating it is the more dangerous mistake.
- **"STEP LOSS reported by SMC"** → lower `FUR_U_MAX`, raise `SMC_CURRENT_mA`, or lighten the arm tip.
- **Buzzing** → lower the pendulum-rate gain (`K[3]`) or the filter frequency (`f`), or set the notch (`n`) to the arm's vibration frequency.
