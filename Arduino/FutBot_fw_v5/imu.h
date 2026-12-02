#pragma once
#include "robot_config.h"
#include <Adafruit_BNO08x.h>

// ═══════════════════════════════════════════════════════════
//  imu.h
//  BNO085 wrapper — reports yaw/pitch/roll via rotation vector.
//  I2C address 0x4A, direct connection (no level shifter needed —
//  BNO085 breakout has onboard 3.3V regulator + logic, VIN tolerates 5V).
//
//  v3: hardware reset through RST pin (IMU_RESET_PIN), driven open-drain
//  (only pulled LOW, never driven HIGH), data age tracking and automatic
//  recovery when data goes stale or the sensor was not found at boot.
// ═══════════════════════════════════════════════════════════

struct EulerAngles {
    float yaw;    // degrees, 0-360 (heading)
    float pitch;
    float roll;
};

class IMU {
public:
    bool  begin();               // Init sensor (with reset + retries), enable reports
    void  update();               // Call every loop — processes new sensor events
    float getYaw();               // Last known heading in degrees (0-360)
    float getPitch();
    float getRoll();
    bool  isReady();              // True once first valid reading arrives
    uint8_t getAccuracy();        // Calibration accuracy: 0 (unreliable) to 3 (high)

    // Gyroscope — raw angular velocity (deg/s), separate report from orientation.
    float getGyroX();             // deg/s
    float getGyroY();
    float getGyroZ();
    bool  gyroReady();

    // v4: accelerometer (m/s^2, sensor frame, includes gravity) and data ages
    float getAccX();
    float getAccY();
    float getAccZ();
    uint32_t getGyroAgeMs();      // ms since last gyro event (0xFFFFFFFF if never)
    uint32_t getAccAgeMs();       // ms since last accel event

    // v3: ms since the last orientation event (0xFFFFFFFF if never received)
    uint32_t getAgeMs();
    bool  isFound();              // begin_I2C succeeded (sensor answering on the bus)
    uint16_t getRecoveries();     // number of runtime recoveries done since boot

    // v3: call from loop() only when the robot is stopped. If data is stale
    // (> IMU_STALE_MS) or the sensor is missing, resets it through RST and
    // re-inits, at most once every IMU_RECOVER_INTERVAL_MS. Blocks ~0.5 s.
    void  recoverIfNeeded();

private:
    Adafruit_BNO08x _bno;         // no reset pin given: the library would drive it HIGH (5 V)
    sh2_SensorValue_t _sensorValue;
    EulerAngles _euler;
    bool _ready;
    bool _found;                  // true only if begin_I2C succeeded; guards update()
    uint8_t _accuracy;

    float _gyroX, _gyroY, _gyroZ;
    bool _gyroReady;

    float _accX, _accY, _accZ;
    uint32_t _lastGyroMs, _lastAccMs;
    bool _accReady;

    uint32_t _lastEventMs;        // millis() of last orientation event
    uint32_t _lastRecoverMs;      // millis() of last recovery attempt
    uint16_t _recoveries;

    void _hwReset();              // open-drain LOW pulse on IMU_RESET_PIN
    bool _initOnce();             // reset + begin_I2C + reports, one attempt
    void _quaternionToEuler(float qr, float qi, float qj, float qk);
    void _setReports();
};

extern IMU imu;
