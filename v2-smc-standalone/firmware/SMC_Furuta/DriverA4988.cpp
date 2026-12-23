#include "DriverA4988.h"

bool DriverA4988::begin() {
    pinMode(_rst, OUTPUT);
    digitalWrite(_rst, HIGH);   // RST must be HIGH to step (SLEEP tied HIGH on board)
    pinMode(_ms1, OUTPUT);
    pinMode(_ms2, OUTPUT);
    pinMode(_ms3, OUTPUT);
    setMicrosteps(_microsteps);
    return true;
}

void DriverA4988::setMicrosteps(uint16_t microsteps) {
    // A4988 MS1/MS2/MS3 truth table (only 1,2,4,8,16 supported).
    bool m1, m2, m3;
    switch (microsteps) {
        case 1:  m1 = 0; m2 = 0; m3 = 0; break;  // full
        case 2:  m1 = 1; m2 = 0; m3 = 0; break;  // half
        case 4:  m1 = 0; m2 = 1; m3 = 0; break;  // quarter
        case 8:  m1 = 1; m2 = 1; m3 = 0; break;  // eighth
        case 16: m1 = 1; m2 = 1; m3 = 1; break;  // sixteenth
        default:                                  // clamp unsupported values to 16
            m1 = 1; m2 = 1; m3 = 1; microsteps = 16; break;
    }
    digitalWrite(_ms1, m1);
    digitalWrite(_ms2, m2);
    digitalWrite(_ms3, m3);
    _microsteps = microsteps;
}
