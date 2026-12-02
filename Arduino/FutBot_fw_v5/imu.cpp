#include "imu.h"
#include <Arduino.h>
#include <math.h>

// ═══════════════════════════════════════════════════════════
//  imu.cpp
// ═══════════════════════════════════════════════════════════

IMU imu;

// Open-drain reset pulse: the breakout keeps RST pulled up to its own logic
// level, so we only ever pull it LOW and then release it (INPUT, high-Z).
// This never puts 5 V on RST.
void IMU::_hwReset() {
    pinMode(IMU_RESET_PIN, OUTPUT);
    digitalWrite(IMU_RESET_PIN, LOW);
    delay(IMU_RESET_PULSE_MS);
    pinMode(IMU_RESET_PIN, INPUT);
    delay(IMU_RESET_BOOT_MS);     // BNO085 boot time before it answers on I2C
}

// One full init attempt: hardware reset, find sensor, enable reports.
bool IMU::_initOnce() {
    _hwReset();
    if (!_bno.begin_I2C(IMU_I2C_ADDR)) return false;
    _setReports();
    return true;
}

bool IMU::begin() {
    // I2C already initialized by MotorController (Adafruit_MotorShield calls Wire.begin())
    pinMode(IMU_RESET_PIN, INPUT);  // release RST (pulled up on the breakout)
    _found = false;
    _ready = false;
    _accuracy = 0;
    _gyroReady = false;
    _gyroX = _gyroY = _gyroZ = 0.0f;
    _accX = _accY = _accZ = 0.0f;
    _accReady = false;
    _lastGyroMs = _lastAccMs = 0;
    _lastEventMs = 0;
    _lastRecoverMs = millis();
    _recoveries = 0;

    for (uint8_t attempt = 1; attempt <= IMU_INIT_ATTEMPTS; attempt++) {
        if (_initOnce()) { _found = true; break; }
        Serial.print(F("IMU: attempt ")); Serial.print(attempt);
        Serial.println(F(" failed (RST pulse + retry)"));
    }
    if (!_found) {
        Serial.println(F("IMU: BNO085 not found at 0x4A — check wiring (will retry when stopped)"));
        return false;
    }
    _lastEventMs = millis();        // start the stale timer from init
    Serial.println(F("IMU: BNO085 init OK (0x4A)"));
    return true;
}

void IMU::_setReports() {
    // ARVR-stabilized rotation vector — best for heading-hold applications,
    // filters out small vibrations better than the raw game rotation vector.
    // v4: explicit report intervals to keep the 100 kHz I2C bus load low.
    if (!_bno.enableReport(SH2_ARVR_STABILIZED_RV, IMU_RV_REPORT_US)) {
        Serial.println(F("IMU: failed to enable rotation vector report"));
    }
    // Calibrated gyroscope — raw angular velocity, independent from the
    // fused orientation estimate above.
    if (!_bno.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_REPORT_US)) {
        Serial.println(F("IMU: failed to enable gyroscope report"));
    }
    // v4: accelerometer (with gravity) for the odometry assignment plots
    if (!_bno.enableReport(SH2_ACCELEROMETER, IMU_REPORT_US)) {
        Serial.println(F("IMU: failed to enable accelerometer report"));
    }
}

void IMU::update() {
    // If init failed, the library's HAL is not set up and sh2_service()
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
            _lastEventMs = millis();
        } else if (_sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            // Raw values are rad/s — convert to deg/s for consistency with Euler angles
            _gyroX = _sensorValue.un.gyroscope.x * RAD_TO_DEG;
            _gyroY = _sensorValue.un.gyroscope.y * RAD_TO_DEG;
            _gyroZ = _sensorValue.un.gyroscope.z * RAD_TO_DEG;
            _gyroReady = true;
            _lastGyroMs = millis();
        } else if (_sensorValue.sensorId == SH2_ACCELEROMETER) {
            _accX = _sensorValue.un.accelerometer.x;
            _accY = _sensorValue.un.accelerometer.y;
            _accZ = _sensorValue.un.accelerometer.z;
            _accReady = true;
            _lastAccMs = millis();
        }
    }
}

void IMU::recoverIfNeeded() {
    uint32_t now = millis();
    if (now - _lastRecoverMs < IMU_RECOVER_INTERVAL_MS) return;

    bool stale = _found && (now - _lastEventMs > IMU_STALE_MS);
    if (_found && !stale) return;

    _lastRecoverMs = now;
    Serial.println(stale ? F("IMU: data stale — resetting sensor")
                         : F("IMU: not found — resetting sensor"));
    _ready = false;
    _gyroReady = false;
    _found = _initOnce();
    _recoveries++;
    if (_found) {
        _lastEventMs = millis();
        Serial.println(F("IMU: recovery OK"));
    } else {
        Serial.println(F("IMU: recovery failed (sensor not answering)"));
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

uint32_t IMU::getAgeMs() {
    if (!_ready) return 0xFFFFFFFFUL;
    return millis() - _lastEventMs;
}
float IMU::getAccX() { return _accX; }
float IMU::getAccY() { return _accY; }
float IMU::getAccZ() { return _accZ; }
uint32_t IMU::getGyroAgeMs() { return _gyroReady ? millis() - _lastGyroMs : 0xFFFFFFFFUL; }
uint32_t IMU::getAccAgeMs()  { return _accReady  ? millis() - _lastAccMs  : 0xFFFFFFFFUL; }

bool     IMU::isFound()        { return _found; }
uint16_t IMU::getRecoveries()  { return _recoveries; }
