# Furuta Pendulum: a stepper motor balancing an inverted pendulum

A 3D-printed rotary inverted pendulum (Furuta pendulum) that **swings itself up and balances**, driven by a NEMA17 stepper on the **SMC stepper motor controller board** by Third I Robotics. LQR control at 500 Hz, energy-based swing-up, and it fights back when you push it.

<p align="center">
  <img src="docs/furuta_balancing.jpg" width="360" alt="Furuta pendulum balancing">
</p>

▶️ **Video:** [A Stepper Motor Balances an Inverted Pendulum | LQR from Scratch (ESP32 + CAN)](https://youtu.be/Tp4e95iAJT4): build, physics, LQR and live demos.

## Two versions

| Version | Folder | How it works | Status |
|---|---|---|---|
| **v1: ESP32-S3 + SMC** | [`v1-esp32s3-plus-smc/`](v1-esp32s3-plus-smc/) | An ESP32-S3 reads the pendulum angle (AS5600), runs the LQR and swing-up, and sends a velocity command to the SMC board over **CAN, 500 times a second**. The SMC runs its standard firmware and just drives the motor. | ✅ Working, shown in the video |
| **v2: SMC standalone** | [`v2-smc-standalone/`](v2-smc-standalone/) | The SMC board rides on the arm and its own built-in AS5600L reads the pendulum magnet. The SMC does everything by itself: sensing, control and driving the motor. One board, no extra hardware. Runs on a battery and is controlled from a phone through a web page the SMC serves itself (no router, no PC). | ✅ Working, firmware in [Releases](https://github.com/bandasaikrishna/furuta-pendulum/releases/latest) |

```
v1:  AS5600 --I2C--> [ESP32-S3: LQR + swing-up] ==CAN 500 Hz RUN_VELOCITY==> [SMC board] --> NEMA17 arm
v2:  magnet  ------> [SMC board on the arm: AS5600L + LQR + swing-up + driver] ---------------> NEMA17 arm
```

Each version folder has its own README with the parts list, wiring, printing and assembly, flashing and bring-up steps.

## Repository layout

```
furuta-pendulum/
├── docs/                    photos used in the READMEs
├── v1-esp32s3-plus-smc/     ESP32-S3 controller + SMC over CAN (complete)
│   ├── arduino/furuta/      controller firmware (Arduino IDE sketch)
│   ├── tools/               live plotter (PC)
│   ├── sim/                 LQR design + nonlinear simulation with latency
│   └── cad/                 STL and STEP files for the printed parts
└── v2-smc-standalone/       SMC-only version
    ├── firmware/SMC_Furuta/ SMC firmware (Arduino IDE sketch; ready-built .bin in Releases)
    ├── web/                 phone control page (served by the board)
    ├── tools/               live plotter + console (PC)
    └── cad/                 the new arm (other parts from v1)
```

## The SMC board

The SMC is a closed-loop stepper motor controller (ESP32-S3, swappable StepStick drivers, AS5600L encoder, CAN / I2C / Wi-Fi). More: [www.thirdirobotics.com](https://www.thirdirobotics.com/)
