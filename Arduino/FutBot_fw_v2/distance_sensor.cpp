#include "distance_sensor.h"
#include <Arduino.h>

// ═══════════════════════════════════════════════════════════
//  distance_sensor.cpp
// ═══════════════════════════════════════════════════════════

DistanceSensor frontTOF;

bool DistanceSensor::begin() {
    _tof.setAddress(VL_I2C_ADDR);  // no-op if already at default 0x29
    _tof.setTimeout(500);

    if (!_tof.init()) {
        Serial.println(F("DistanceSensor: VL53L0X not found at 0x29 — check wiring"));
        _ready = false;
        return false;
    }

    // Continuous mode — startContinuous() runs measurements in the
    // background; readRangeContinuousMillimeters() is non-blocking
    // as long as a fresh value isn't required immediately.
    _tof.startContinuous();
    _lastDistanceMM = -1.0f;
    _ready = true;

    Serial.println(F("DistanceSensor: VL53L0X init OK (0x29)"));
    return true;
}

void DistanceSensor::update() {
    if (!_ready) return;

    uint16_t mm = _tof.readRangeContinuousMillimeters();

    if (_tof.timeoutOccurred()) {
        // Keep last known good value — don't overwrite with garbage
        return;
    }

    _lastDistanceMM = (float)mm;
}

float DistanceSensor::getDistanceMM() { return _lastDistanceMM; }
float DistanceSensor::getDistanceCM() { return _lastDistanceMM / 10.0f; }
bool  DistanceSensor::isReady()       { return _ready; }
