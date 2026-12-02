#include "imu.h"
#include <Arduino.h>
#include <math.h>

// ═══════════════════════════════════════════════════════════
//  imu.cpp
// ═══════════════════════════════════════════════════════════

IMU imu;

bool IMU::begin() {
    // I2C already initialized by MotorController (Adafruit_MotorShield calls Wire.begin())
    // v2: retry, because the BNO085 sometimes doesn't answer on the first try
    // (seen with the motor battery connected).
    _found = false;
    _ready = false;
    for (uint8_t attempt = 1; attempt <= IMU_INIT_ATTEMPTS; attempt++) {
        if (_bno.begin_I2C(IMU_I2C_ADDR)) { _found = true; break; }
        Serial.print(F("IMU: attempt ")); Serial.print(attempt);
        Serial.println(F(" failed"));
        delay(IMU_INIT_RETRY_MS);
    }
    if (!_found) {
        Serial.println(F("IMU: BNO085 not found at 0x4A — check wiring (IMU disabled)"));
        return false;
    }

    _setReports();
    _ready = false;  // becomes true once first sensor event arrives
    _accuracy = 0;
    _gyroReady = false;
    _gyroX = _gyroY = _gyroZ = 0.0f;

    Serial.println(F("IMU: BNO085 init OK (0x4A)"));
    return true;
}

void IMU::_setReports() {
    // ARVR-stabilized rotation vector — best for heading-hold applications,
    // filters out small vibrations better than the raw game rotation vector.
    if (!_bno.enableReport(SH2_ARVR_STABILIZED_RV)) {
        Serial.println(F("IMU: failed to enable rotation vector report"));
    }

    // Calibrated gyroscope — raw angular velocity, independent from the
    // fused orientation estimate above. Satisfies "S4: gyroscope" as a
    // distinct measurement from "S3: IMU orientation".
    if (!_bno.enableReport(SH2_GYROSCOPE_CALIBRATED)) {
        Serial.println(F("IMU: failed to enable gyroscope report"));
    }
}

void IMU::update() {
    // v2: if init failed, the library's HAL is not set up and sh2_service()
    // jumps to address 0 (sketch restarts in a loop). Skip entirely.
    if (!_found) return;

    if (_bno.wasReset()) {
        Serial.println(F("IMU: sensor reset detected — re-enabling reports"));
        _setReports();
    }

    if (_bno.getSensorEvent(&_sensorValue)) {
        if (_sensorValue.sensorId == SH2_ARVR_STABILIZED_RV) {
            _quaternionToEuler(
                _sensorValue.un.arvrStabilizedRV.real,
                _sensorValue.un.arvrStabilizedRV.i,
                _sensorValue.un.arvrStabilizedRV.j,
                _sensorValue.un.arvrStabilizedRV.k
            );
            _accuracy = _sensorValue.status;  // 0-3, improves as sensor settles
            _ready = true;
        } else if (_sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            // Raw values are rad/s — convert to deg/s for consistency with Euler angles
            _gyroX = _sensorValue.un.gyroscope.x * RAD_TO_DEG;
            _gyroY = _sensorValue.un.gyroscope.y * RAD_TO_DEG;
            _gyroZ = _sensorValue.un.gyroscope.z * RAD_TO_DEG;
            _gyroReady = true;
        }
    }
}

void IMU::_quaternionToEuler(float qr, float qi, float qj, float qk) {
    // Standard quaternion → Euler (yaw/pitch/roll), degrees.
    float sqr = sq(qr), sqi = sq(qi), sqj = sq(qj), sqk = sq(qk);

    _euler.yaw   = atan2(2.0f * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
    _euler.pitch = asin(-2.0f * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
    _euler.roll  = atan2(2.0f * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

    _euler.yaw   *= RAD_TO_DEG;
    _euler.pitch *= RAD_TO_DEG;
    _euler.roll  *= RAD_TO_DEG;

    // Normalize yaw to 0-360 (atan2 returns -180 to 180)
    if (_euler.yaw < 0) _euler.yaw += 360.0f;
}

float IMU::getYaw()   { return _euler.yaw; }
float IMU::getPitch() { return _euler.pitch; }
float IMU::getRoll()  { return _euler.roll; }
bool  IMU::isReady()  { return _ready; }
uint8_t IMU::getAccuracy() { return _accuracy; }

float IMU::getGyroX() { return _gyroX; }
float IMU::getGyroY() { return _gyroY; }
float IMU::getGyroZ() { return _gyroZ; }
bool  IMU::gyroReady() { return _gyroReady; }
