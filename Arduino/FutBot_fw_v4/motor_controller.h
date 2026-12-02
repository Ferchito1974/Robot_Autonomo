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

// v4: control modes.
//  CLOSED : feedforward + PID per wheel (original behaviour, default)
//  OPEN   : open loop, PWM = offset_i + gain_i * |rpm| from per-motor
//           calibration. No PID, no correction from encoder feedback.
//  RAW    : PWM set directly per motor (used for PWM -> RPM calibration)
enum ControlMode : uint8_t { MODE_CLOSED = 0, MODE_OPEN = 1, MODE_RAW = 2 };

class MotorController {
public:
    void  begin();
    void  setSpeed(uint8_t motorIdx, float rpm);
    void  update();       // RPM measurement + PID — call every MOTOR_CONTROL_MS
    void  stopAll();
    void  hardStop();

    // v4
    void  setMode(ControlMode m);
    ControlMode getMode() { return _mode; }
    void  setCalibration(uint8_t motorIdx, float offsetPwm, float gainPwmPerRpm);
    void  setRawPWM(uint8_t motorIdx, int pwm);   // signed, RAW mode only
    int   getAppliedPWM(uint8_t motorIdx);        // signed PWM last sent (wheel convention)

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

    // v4
    ControlMode          _mode;
    float                _ffOffset[3];   // PWM where the wheel starts turning
    float                _ffGain[3];     // PWM per RPM above the offset
    int                  _rawPwm[3];
    int                  _appliedPwm[3];

    void  _applyPWM(uint8_t idx, int signedPwm);  // no deadband, no PID
    void  _applyOutput(uint8_t idx, float output);
    float _runPID(uint8_t idx);
    void  _updateRPM();
};

extern volatile long encCount[3];
extern MotorController motors;
