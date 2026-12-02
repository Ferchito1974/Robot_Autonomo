#pragma once
#include "robot_config.h"
#include <Adafruit_MotorShield.h>

// ═══════════════════════════════════════════════════════════
//  motor_controller.h  (FutBot_fw_v5)
//  Per-wheel speed control + encoder ISRs.
//
//  v5 changes (for the PID trajectory-tracking project):
//   * Signed PID error (encoder signs are correct since v2), so a wheel
//     can be driven and corrected in both directions.
//   * Feedforward from the measured PWM->RPM calibration line
//     (offset + gain*|rpm|), not the old "150 PWM = 600 RPM" guess.
//   * Gains, integral limit, PWM saturation and start-up deadband are
//     runtime parameters (set from the Pi), defaults in robot_config.h.
//   * PWM saturation up to 255 (was capped at 150).
//   * RPM measured every control period (20 ms) over a 100 ms window.
//   * Derivative on the measurement (no kick on setpoint changes) and
//     conditional integration as anti-windup.
// ═══════════════════════════════════════════════════════════

struct PIDState {
    float    setpoint_rpm;
    float    integral;      // in PWM units
    float    prev_rpm;      // for derivative on measurement
    float    last_p, last_i, last_d, last_ff;   // terms of the last cycle (debug)
};

// Control modes.
//  CLOSED : feedforward + PID per wheel (default)
//  OPEN   : feedforward only (PWM from the calibration line, no encoders)
//  RAW    : PWM set directly per motor (identification / calibration)
enum ControlMode : uint8_t { MODE_CLOSED = 0, MODE_OPEN = 1, MODE_RAW = 2 };

class MotorController {
public:
    void  begin();
    void  setSpeed(uint8_t motorIdx, float rpm);
    void  update();               // call every loop; control runs every MOTOR_CONTROL_MS
    void  stopAll();
    void  hardStop();

    float getCurrentRPM(uint8_t motorIdx);
    float getSetpointRPM(uint8_t motorIdx);
    float getPositionMM(uint8_t motorIdx);
    long  getEncoderCount(uint8_t motorIdx);
    void  resetPositions();

    void  setMode(ControlMode m);
    ControlMode getMode() { return _mode; }
    void  setCalibration(uint8_t motorIdx, float offsetPwm, float gainPwmPerRpm);
    void  setRawPWM(uint8_t motorIdx, int pwm);   // signed, RAW mode only
    int   getAppliedPWM(uint8_t motorIdx);        // signed PWM last sent (wheel convention)

    // v5 runtime tuning
    void  setGains(float kp, float ki, float kd, float imax);
    void  setLimits(int pwmMax, int deadband);
    void  setFeedforward(bool on) { _ffOn = on; }
    void  printConfig();
    const PIDState& pid(uint8_t i) { return _pid[i]; }

private:
    Adafruit_MotorShield _shield;
    Adafruit_DCMotor*    _motor[3];
    PIDState             _pid[3];
    float                _currentRPM[3];
    uint32_t             _lastPIDTime;

    // RPM window (ring buffer of counts, one per control period)
    long                 _cntHist[3][RPM_WINDOW_SAMPLES + 1];
    uint8_t              _histIdx;
    uint8_t              _histFill;

    ControlMode          _mode;
    float                _ffOffset[3];   // PWM where the wheel starts turning
    float                _ffGain[3];     // PWM per RPM above the offset
    int                  _rawPwm[3];
    int                  _appliedPwm[3];

    float                _kp, _ki, _kd, _imax;
    int                  _pwmMax, _deadband;
    bool                 _ffOn;

    void  _applyPWM(uint8_t idx, int signedPwm);  // saturation + direction flags
    float _feedforward(uint8_t idx, float sp);
    float _runPID(uint8_t idx, float dt);
    void  _updateRPM(float dt);
};

extern volatile long encCount[3];
extern MotorController motors;
