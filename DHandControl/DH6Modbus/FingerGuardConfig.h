#pragma once
#include "FingerGuard.h"

// LASF, positive axial load on closure. The initial trial thresholds come from
// the finger-contact-guard branch (a439f99), not a continuous-load rating.
// Check the sign and unloaded offset on the installed drives before loading.
// Values are compiled into the ESP32 sketch; drive Flash is not written.
constexpr bool FINGER_GUARD_ARMED = true;
// Commission one finger with e.g. 0x01; full teleoperation requires all five.
constexpr uint8_t FINGER_GUARD_MASK = 0x1F;
constexpr uint16_t FINGER_STREAM_TIMEOUT_MS = 300; // applies to atomic stream commands
constexpr uint16_t FINGER_GUARD_SLOT_MS = 4; // nominal <=50 Hz per finger (5 fingers)
constexpr uint16_t FINGER_GUARD_UART_TIMEOUT_MS = 5;
constexpr uint16_t FINGER_GUARD_UART_QUARANTINE_MS = 25;
inline mh6::FingerLimits fingerGuardLimits(uint8_t id) {
    mh6::FingerLimits limits;
    if (id < 1 || id > 5) return limits;
    // Match the mechanical bounds from the checkpoint mh6_hardware.json.
    constexpr int16_t maximum[] = {1500, 1800, 1950, 1950, 1950};
    constexpr uint16_t holdForceG[] = {400, 400, 400, 400, 400}; // axial gf, F1..F5
    limits.minimum = 20;
    limits.maximum = maximum[id-1];
    limits.forceControlEnabled = true;
    limits.forceSign = 1;
    limits.releaseForceG = 100;
    limits.contactForceG = 300;
    limits.holdForceG = holdForceG[id-1];
    limits.limitForceG = 600; // start unloading without waiting for debounce
    limits.dangerForceG = 1000;
    limits.continuousCurrentMa = 800;
    limits.tripCurrentMa = 1200;
    limits.maximumTemperatureC = 45;
    limits.holdStepsPerSecondPerG = 0.2; // experimental position-loop gain, steps/(s gf)
    limits.deadbandG = 10;
    return limits;
}
