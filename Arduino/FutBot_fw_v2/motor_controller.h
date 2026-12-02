#pragma once
#include "robot_config.h"
#include <Adafruit_MotorShield.h>

// ═══════════════════════════════════════════════════════════
//  motor_controller.h
//  Architecture ported from working N20 codebase.
//  PID per wheel + encoder ISR (RISING on A, read B for dir)
// ═══════════════════════════════════════════════════════════

struct PIDState {
    float    setpoint_rpm;
    float    integral;
    float    prev_error;
    uint32_t last_time_ms;
};

class MotorController {
public:
    void  begin();
    void  setSpeed(uint8_t motorIdx, float rpm);
    void  update();       // RPM measurement + PID — call every MOTOR_CONTROL_MS
    void  stopAll();
    void  hardStop();

    float getCurrentRPM(uint8_t motorIdx);
    float getPositionMM(uint8_t motorIdx);
    long  getEncoderCount(uint8_t motorIdx);
    void  resetPositions();

private:
    Adafruit_MotorShield _shield;
    Adafruit_DCMotor*    _motor[3];
    PIDState             _pid[3];
    float                _currentRPM[3];
    long                 _lastCount[3];
    uint32_t             _lastRPMTime;
    uint32_t             _lastPIDTime;

    void  _applyOutput(uint8_t idx, float output);
    float _runPID(uint8_t idx);
    void  _updateRPM();
};

extern volatile long encCount[3];
extern MotorController motors;
