# v2: SMC standalone (coming soon)

In this version the **SMC board does everything by itself**: no ESP32-S3, no external encoder.

- The SMC board is mounted **on the arm**, upright, with its built-in **AS5600L** facing the pendulum magnet across a 1.5 mm air gap.
- Custom SMC firmware reads the pendulum, runs the LQR balance and swing-up, and drives the motor directly.
- Same pendulum, bearings, printed shaft and magnet cap as [v1](../v1-esp32s3-plus-smc/); only the arm changes.

Firmware, CAD and build notes will be added here when the project is complete.
