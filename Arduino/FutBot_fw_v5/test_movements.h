#pragma once
#include "motor_controller.h"
#include "kinematics.h"
#include "imu.h"
#include "distance_sensor.h"

// ═══════════════════════════════════════════════════════════
//  test_movements.h
//  Ported from working N20 codebase.
//  Rotations are open-loop by time — BNO085 will replace this.
// ═══════════════════════════════════════════════════════════

class TestMovements {
public:
    TestMovements(MotorController* motors);

    void processCommand(char cmd);

    // Velocity protocol: called from loop() when '<' is detected
    // Parses "<vx,vy,omega>\n" and applies continuous velocity
    void parseVelocityCmd(const char* buf);

    // Set velocity directly (used by parser and future vision code)
    void setVelocity(float vx, float vy, float omega);

    // Call in loop() — runs PID continuously while in velocity mode
    void updateVelocityMode();

    // Call in loop() — stops motors if no velocity cmd received recently
    void checkTimeout();

    // v3: true while continuous velocity commands are active (robot may move)
    bool isVelocityMode() { return _velocityMode; }

    // v4: raw PWM per wheel (calibration). Same 500 ms timeout as velocity
    // mode, so it must be refreshed by the Pi or the motors stop.
    void setRawPWM(int p1, int p2, int p3);

    // v5: wheel speed setpoints in RPM (used by the 2-motor differential
    // controller on the Pi). Same 500 ms timeout as velocity mode.
    void setWheelRPM(float r1, float r2, float r3);

    void moveForward();
    void moveBackward();
    void moveLeft();
    void moveRight();
    void moveDiagonalFL();
    void moveDiagonalFR();

    void rotateTime(int angle_deg, bool clockwise);
    void spinContinuous(bool clockwise);
    void calibrateRotation();
    void moveDistance(float cm, bool forward);

    void printStatus();
    void printSensorStatus();   // IMU yaw/pitch/roll + ToF distance
    void stop();

private:
    MotorController* _motors;
    uint32_t _lastVelocityCmd;  // Timestamp of last velocity command
    bool _velocityMode;          // True when receiving continuous velocity cmds

    void _move(float vx, float vy, float omega, uint32_t duration_ms);
    void _applyVelocity(float vx, float vy, float omega);
};
