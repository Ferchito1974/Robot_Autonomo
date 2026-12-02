#pragma once
#include "robot_config.h"
#include <Adafruit_BNO08x.h>

// ═══════════════════════════════════════════════════════════
//  imu.h
//  BNO085 wrapper — reports yaw/pitch/roll via rotation vector.
//  I2C address 0x4A, direct connection (no level shifter needed —
//  BNO085 breakout has onboard 3.3V regulator + logic, VIN tolerates 5V).
// ═══════════════════════════════════════════════════════════

struct EulerAngles {
    float yaw;    // degrees, 0-360 (heading)
    float pitch;
    float roll;
};

class IMU {
public:
    bool  begin();               // Init sensor, enable rotation vector report
    void  update();               // Call every loop — processes new sensor events
    float getYaw();               // Last known heading in degrees (0-360)
    float getPitch();
    float getRoll();
    bool  isReady();              // True once first valid reading arrives
    uint8_t getAccuracy();        // Calibration accuracy: 0 (unreliable) to 3 (high)

    // Gyroscope — raw angular velocity (deg/s), separate report from orientation.
    // Kept distinct from yaw/pitch/roll so S3 (orientation) and S4 (gyro)
    // requirements map to genuinely different sensor reports, not the same
    // data presented twice.
    float getGyroX();             // deg/s
    float getGyroY();
    float getGyroZ();
    bool  gyroReady();

private:
    Adafruit_BNO08x _bno;
    sh2_SensorValue_t _sensorValue;
    EulerAngles _euler;
    bool _ready;
    bool _found;      // v2: true only if begin_I2C succeeded; guards update()
    uint8_t _accuracy;

    float _gyroX, _gyroY, _gyroZ;
    bool _gyroReady;

    void _quaternionToEuler(float qr, float qi, float qj, float qk);
    void _setReports();
};

extern IMU imu;
