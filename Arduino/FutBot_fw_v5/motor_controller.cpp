#include "motor_controller.h"
#include <Arduino.h>

// ═══════════════════════════════════════════════════════════
//  motor_controller.cpp  (FutBot_fw_v5, see header for changes)
// ═══════════════════════════════════════════════════════════

volatile long encCount[3] = {0, 0, 0};
MotorController motors;

// ISR: RISING on pin A, read pin B for direction (same logic on the 3 wheels
// since v2; validated with in-place rotations on 18-nov-2026).
void enc1ISR() { encCount[0] += (digitalRead(ENC1_B_PIN) == HIGH) ? -1 :  1; }
void enc2ISR() { encCount[1] += (digitalRead(ENC2_B_PIN) == HIGH) ? -1 :  1; }
void enc3ISR() { encCount[2] += (digitalRead(ENC3_B_PIN) == HIGH) ? -1 :  1; }

static long readCount(uint8_t i) {
    noInterrupts();
    long c = encCount[i];
    interrupts();
    return c;
}

// ─────────────────────────────────────────────────────────────

void MotorController::begin() {
    _shield = Adafruit_MotorShield();
    _shield.begin();

    uint8_t ports[3] = {MOTOR1_PORT, MOTOR2_PORT, MOTOR3_PORT};
    for (uint8_t i = 0; i < 3; i++) {
        _motor[i] = _shield.getMotor(ports[i]);
        _motor[i]->setSpeed(0);
        _motor[i]->run(RELEASE);
        _pid[i] = {0, 0, 0, 0, 0, 0, 0};
        _currentRPM[i] = 0.0f;
        _ffOffset[i]   = OPEN_LOOP_DEFAULT_OFFSET;
        _ffGain[i]     = OPEN_LOOP_DEFAULT_GAIN;
        _rawPwm[i]     = 0;
        _appliedPwm[i] = 0;
        for (uint8_t k = 0; k <= RPM_WINDOW_SAMPLES; k++) _cntHist[i][k] = 0;
    }
    _histIdx = 0;
    _histFill = 0;
    _lastPIDTime = millis();
    _mode = MODE_CLOSED;
    _kp = PID_KP; _ki = PID_KI; _kd = PID_KD; _imax = PID_INTEGRAL_MAX;
    _pwmMax = PID_OUTPUT_MAX;
    _deadband = PWM_DEADBAND;
    _ffOn = true;

    pinMode(ENC1_A_PIN, INPUT_PULLUP); pinMode(ENC1_B_PIN, INPUT_PULLUP);
    pinMode(ENC2_A_PIN, INPUT_PULLUP); pinMode(ENC2_B_PIN, INPUT_PULLUP);
    pinMode(ENC3_A_PIN, INPUT_PULLUP); pinMode(ENC3_B_PIN, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC1_A_PIN), enc1ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A_PIN), enc2ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A_PIN), enc3ISR, RISING);

    Serial.println(F("MotorController v5: init OK (signed PID, FF, PWM max 255)"));
}

void MotorController::setSpeed(uint8_t motorIdx, float rpm) {
    if (motorIdx >= 3) return;
    // reset the integral when the wheel direction changes
    if ((rpm > 0) != (_pid[motorIdx].setpoint_rpm > 0)) _pid[motorIdx].integral = 0.0f;
    _pid[motorIdx].setpoint_rpm = rpm;
}

void MotorController::update() {
    // Everything runs once per control period (MOTOR_CONTROL_MS).
    // Stop (setpoint 0) is also applied here at most 20 ms later, and
    // stopAll() brakes immediately for the safety stop.
    uint32_t now = millis();
    uint32_t elapsed = now - _lastPIDTime;
    if (elapsed < MOTOR_CONTROL_MS) return;
    _lastPIDTime = now;
    float dt = elapsed / 1000.0f;

    // v5 fix (23-nov-2026): update() is not called while the robot is idle, so
    // the first cycle of a new command saw a dt of seconds -> the integral
    // jumped to its limit and the first RPM window was wrong (179 % overshoot
    // in the first real step test). After a gap, resynchronize instead.
    if (elapsed > 3 * MOTOR_CONTROL_MS) {
        dt = MOTOR_CONTROL_MS / 1000.0f;
        for (uint8_t i = 0; i < 3; i++) {
            long c = readCount(i);
            for (uint8_t k = 0; k <= RPM_WINDOW_SAMPLES; k++) _cntHist[i][k] = c;
            _currentRPM[i] = 0.0f;
            _pid[i].integral = 0.0f;
            _pid[i].prev_rpm = 0.0f;
        }
        _histFill = 0;
    }

    _updateRPM(dt);

    if (_mode == MODE_RAW) {
        for (uint8_t i = 0; i < 3; i++) _applyPWM(i, _rawPwm[i]);
        return;
    }

    for (uint8_t i = 0; i < 3; i++) {
        float sp = _pid[i].setpoint_rpm;
        if (abs(sp) < 1.0f) {
            // Stopped wheel: active brake. In the 2-motor configuration this
            // locks wheel 1, which is what makes the robot non-holonomic.
            _motor[i]->run(BRAKE);
            _motor[i]->setSpeed(0);
            _pid[i].integral = 0.0f;
            _pid[i].last_p = _pid[i].last_i = _pid[i].last_d = _pid[i].last_ff = 0.0f;
            _appliedPwm[i] = 0;
            continue;
        }
        float u = (_mode == MODE_OPEN) ? _feedforward(i, sp) : _runPID(i, dt);
        // start-up deadband: only while the wheel is still stopped
        if (abs(_currentRPM[i]) < 5.0f && abs(u) > 0.5f && abs(u) < _deadband)
            u = (u > 0) ? _deadband : -_deadband;
        _applyPWM(i, (int)u);
    }
}

// Calibrated feedforward: PWM needed for |sp| according to the PWM->RPM line.
float MotorController::_feedforward(uint8_t idx, float sp) {
    float ff = _ffOffset[idx] + _ffGain[idx] * abs(sp);
    return (sp < 0.0f) ? -ff : ff;
}

// u = FF(sp) + Kp*e + I - Kd*d(rpm)/dt, saturated to +/- pwmMax.
float MotorController::_runPID(uint8_t idx, float dt) {
    PIDState& p = _pid[idx];
    float sp = p.setpoint_rpm;
    float meas = _currentRPM[idx];
    float e = sp - meas;

    float ff = _ffOn ? _feedforward(idx, sp) : 0.0f;
    float P = _kp * e;
    float D = (dt > 0.0f) ? -_kd * (meas - p.prev_rpm) / dt : 0.0f;
    p.prev_rpm = meas;

    float iCand = constrain(p.integral + _ki * e * dt, -_imax, _imax);
    float u = ff + P + iCand + D;
    // anti-windup (conditional integration): do not keep integrating
    // when the output is saturated in the same direction as the error
    bool sat = (u > _pwmMax && e > 0) || (u < -_pwmMax && e < 0);
    if (!sat) p.integral = iCand;
    u = ff + P + p.integral + D;

    p.last_ff = ff; p.last_p = P; p.last_i = p.integral; p.last_d = D;
    return constrain(u, -(float)_pwmMax, (float)_pwmMax);
}

void MotorController::_updateRPM(float dt) {
    // ring buffer: one count sample per control period; RPM over the window
    _histIdx = (_histIdx + 1) % (RPM_WINDOW_SAMPLES + 1);
    if (_histFill < RPM_WINDOW_SAMPLES) _histFill++;
    uint8_t oldIdx = (_histIdx + RPM_WINDOW_SAMPLES + 1 - _histFill) % (RPM_WINDOW_SAMPLES + 1);
    float windowMin = (_histFill * dt) / 60.0f;
    for (uint8_t i = 0; i < 3; i++) {
        long c = readCount(i);
        _cntHist[i][_histIdx] = c;
        long delta = c - _cntHist[i][oldIdx];
        _currentRPM[i] = (windowMin > 0) ? ((float)delta / ENCODER_COUNTS_PER_REV) / windowMin : 0.0f;
    }
}

// ── modes, calibration, tuning ───────────────────────────────

void MotorController::setMode(ControlMode m) {
    _mode = m;
    for (uint8_t i = 0; i < 3; i++) {
        _rawPwm[i] = 0;
        _pid[i].integral = 0.0f;
    }
}

void MotorController::setCalibration(uint8_t idx, float offsetPwm, float gainPwmPerRpm) {
    if (idx >= 3) return;
    _ffOffset[idx] = constrain(offsetPwm, 0.0f, 255.0f);
    _ffGain[idx]   = constrain(gainPwmPerRpm, 0.0f, 5.0f);
}

void MotorController::setGains(float kp, float ki, float kd, float imax) {
    _kp = max(kp, 0.0f); _ki = max(ki, 0.0f); _kd = max(kd, 0.0f);
    _imax = constrain(imax, 0.0f, 255.0f);
    for (uint8_t i = 0; i < 3; i++) _pid[i].integral = 0.0f;
}

void MotorController::setLimits(int pwmMax, int deadband) {
    _pwmMax = constrain(pwmMax, 0, 255);
    _deadband = constrain(deadband, 0, 255);
}

void MotorController::printConfig() {
    Serial.print(F("[CFG] mode=")); Serial.print((int)_mode);
    Serial.print(F(" kp=")); Serial.print(_kp, 4);
    Serial.print(F(" ki=")); Serial.print(_ki, 4);
    Serial.print(F(" kd=")); Serial.print(_kd, 4);
    Serial.print(F(" imax=")); Serial.print(_imax, 1);
    Serial.print(F(" pwmMax=")); Serial.print(_pwmMax);
    Serial.print(F(" deadband=")); Serial.print(_deadband);
    Serial.print(F(" ff=")); Serial.println(_ffOn);
}

void MotorController::setRawPWM(uint8_t idx, int pwm) {
    if (idx < 3) _rawPwm[idx] = constrain(pwm, -255, 255);
}

int MotorController::getAppliedPWM(uint8_t idx) {
    return (idx < 3) ? _appliedPwm[idx] : 0;
}

// Signed PWM in wheel convention (+ = positive wheel direction, same as
// the kinematics). Applies the saturation and the MOTORx_REVERSED flags.
void MotorController::_applyPWM(uint8_t idx, int signedPwm) {
    signedPwm = constrain(signedPwm, -_pwmMax, _pwmMax);
    _appliedPwm[idx] = signedPwm;
    if (signedPwm == 0) {
        _motor[idx]->run(BRAKE);
        _motor[idx]->setSpeed(0);
        return;
    }
    const bool reversed[3] = {MOTOR1_REVERSED, MOTOR2_REVERSED, MOTOR3_REVERSED};
    int out = reversed[idx] ? -signedPwm : signedPwm;
    _motor[idx]->setSpeed((uint8_t)abs(out));
    _motor[idx]->run(out >= 0 ? FORWARD : BACKWARD);
}

void MotorController::stopAll() {
    for (uint8_t i = 0; i < 3; i++) {
        _pid[i].setpoint_rpm = 0.0f;
        _pid[i].integral     = 0.0f;
        _rawPwm[i]           = 0;
        _appliedPwm[i]       = 0;
        _motor[i]->run(BRAKE);       // immediate in every mode
        _motor[i]->setSpeed(0);
    }
}

void MotorController::hardStop() { stopAll(); }

float MotorController::getCurrentRPM(uint8_t i)  { return (i < 3) ? _currentRPM[i] : 0.0f; }
float MotorController::getSetpointRPM(uint8_t i) { return (i < 3) ? _pid[i].setpoint_rpm : 0.0f; }

float MotorController::getPositionMM(uint8_t i) {
    if (i >= 3) return 0.0f;
    return ((float)readCount(i) / ENCODER_COUNTS_PER_REV) * WHEEL_CIRCUMFERENCE_MM;
}

long MotorController::getEncoderCount(uint8_t i) { return (i < 3) ? readCount(i) : 0; }

void MotorController::resetPositions() {
    noInterrupts();
    encCount[0] = encCount[1] = encCount[2] = 0;
    interrupts();
    for (uint8_t i = 0; i < 3; i++)
        for (uint8_t k = 0; k <= RPM_WINDOW_SAMPLES; k++) _cntHist[i][k] = 0;
}
