/*
 * SMC_Furuta - standalone rotary (Furuta) inverted pendulum firmware for the
 * Third I Robotics SMC board (ESP32-S3).
 *
 * The SMC board is mounted on the arm: its AS5600 reads the pendulum magnet, its
 * driver turns the arm motor, and balance + swing-up run on the board at 500 Hz.
 * All commands and tuning work over USB and over WiFi (telnet port 23); live data
 * streams over WiFi (UDP 4210). See README.md.
 *
 * Arduino IDE: the same board settings as the stock SMC firmware
 *   (Tools > Board "ESP32-S3-USB-OTG", USB Mode "Hardware CDC and JTAG",
 *   Partition Scheme "Default", Core Debug Level "None", Erase Flash "Disabled").
 * Libraries: FastAccelStepper, TMCStepper (the ones the stock firmware uses).
 */
#include "Furuta.h"

static void consoleTask(void *) { Furuta::consoleLoop(); }

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);      // never stall when no PC is listening on USB
    delay(300);
    Furuta::begin();
    xTaskCreatePinnedToCore(consoleTask, "console", 8192, nullptr, 2, nullptr, 0);
}

void loop() {
    vTaskDelete(nullptr);          // all work runs in the control and console tasks
}
