#include "motor_controller.h"
#include <Arduino.h>

// ═══════════════════════════════════════════════════════════
//  motor_controller.cpp
//  Based on working N20 codebase structure.
//  Added feedforward to handle low encoder resolution at 600RPM.
// ═══════════════════════════════════════════════════════════

volatile long encCount[3] = {0, 0, 0};
MotorController motors;

// ISR: RISING on pin A, read pin B for direction
// v2 (2026-11-18): M1 and M3 signs inverted after the rebuild. Pulse test
// showed M1/M3 counting opposite to the commanded wheel direction while the
// robot rotated correctly in place. Now all three use the same logic.
void enc1ISR() { encCount[0] += (digitalRead(ENC1_B_PIN) == HIGH) ? -1 :  1; }
void enc2ISR() { encCount[1] += (digitalRead(ENC2_B_PIN) == HIGH) ? -1 :  1; }
void enc3ISR() { encCount[2] += (digitalRead(ENC3_B_PIN) == HIGH) ? -1 :  1; }

// ─────────────────────────────────────────────────────────────

void MotorController::begin() {
    _shield = Adafruit_MotorShield();
    _shield.begin();

    uint8_t ports[3] = {MOTOR1_PORT, MOTOR2_PORT, MOTOR3_PORT};
    for (uint8_t i = 0; i < 3; i++) {
        _motor[i] = _shield.getMotor(ports[i]);
        _motor[i]->setSpeed(0);
        _motor[i]->run(RELEASE);

        _pid[i] = {0.0f, 0.0f, 0.0f, (uint32_t)millis()};
        _currentRPM[i] = 0.0f;
        _lastCount[i]  = 0;
    }
    _lastRPMTime = millis();
    _lastPIDTime = millis();

    // v4: start in closed loop with default (uncalibrated) open-loop params
    _mode = MODE_CLOSED;
    for (uint8_t i = 0; i < 3; i++) {
        _ffOffset[i]   = OPEN_LOOP_DEFAULT_OFFSET;
        _ffGain[i]     = OPEN_LOOP_DEFAULT_GAIN;
        _rawPwm[i]     = 0;
        _appliedPwm[i] = 0;
    }

    pinMode(ENC1_A_PIN, INPUT_PULLUP); pinMode(ENC1_B_PIN, INPUT_PULLUP);
    pinMode(ENC2_A_PIN, INPUT_PULLUP); pinMode(ENC2_B_PIN, INPUT_PULLUP);
    pinMode(ENC3_A_PIN, INPUT_PULLUP); pinMode(ENC3_B_PIN, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC1_A_PIN), enc1ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A_PIN), enc2ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A_PIN), enc3ISR, RISING);

    Serial.println(F("MotorController: init OK (M2/M3/M4, 120cpr, FF+PID)"));
}

void MotorController::setSpeed(uint8_t motorIdx, float rpm) {
    if (motorIdx < 3) _pid[motorIdx].setpoint_rpm = rpm;
}

void MotorController::update() {
    _updateRPM();

    // Stop commands (setpoint=0) are always applied immediately.
    // PID for non-zero setpoints only runs every MOTOR_CONTROL_MS.
    // Between PID cycles, motors hold their last PWM undisturbed.
    // Without this gate, rapid calls to update() cause _runPID()
    // to return 0 (dt < 1ms), which sets PWM=0 → micro-stutter.
    uint32_t now = millis();
    bool pidReady = (now - _lastPIDTime >= MOTOR_CONTROL_MS);
    if (pidReady) _lastPIDTime = now;

    // v4: RAW mode — apply the requested PWM directly (calibration only)
    if (_mode == MODE_RAW) {
        if (pidReady) {
            for (uint8_t i = 0; i < 3; i++) _applyPWM(i, _rawPwm[i]);
        }
        return;
    }

    for (uint8_t i = 0; i < 3; i++) {
        if (abs(_pid[i].setpoint_rpm) < 1.0f) {
            // Always immediate — don't wait for PID cycle
            _motor[i]->run(BRAKE);
            _motor[i]->setSpeed(0);
            _pid[i].integral   = 0.0f;
            _pid[i].prev_error = 0.0f;
            _appliedPwm[i]     = 0;
        } else if (pidReady) {
            if (_mode == MODE_OPEN) {
                // v4: open loop — PWM only from the setpoint and the motor's
                // calibration line. Encoders are NOT used here.
                float sp  = _pid[i].setpoint_rpm;
                float pwm = _ffOffset[i] + _ffGain[i] * abs(sp);
                _applyPWM(i, (int)(sp < 0.0f ? -pwm : pwm));
            } else {
                _applyOutput(i, _runPID(i));
            }
        }
        // else: PID not ready, motors hold last PWM
    }
}

// ── v4: modes, calibration, raw PWM ──────────────────────────

void MotorController::setMode(ControlMode m) {
    _mode = m;
    for (uint8_t i = 0; i < 3; i++) {
        _rawPwm[i] = 0;
        _pid[i].integral = 0.0f;
        _pid[i].prev_error = 0.0f;
    }
}

void MotorController::setCalibration(uint8_t idx, float offsetPwm, float gainPwmPerRpm) {
    if (idx >= 3) return;
    _ffOffset[idx] = constrain(offsetPwm, 0.0f, (float)OPEN_LOOP_PWM_MAX);
    _ffGain[idx]   = constrain(gainPwmPerRpm, 0.0f, 5.0f);
}

void MotorController::setRawPWM(uint8_t idx, int pwm) {
    if (idx < 3) _rawPwm[idx] = constrain(pwm, -OPEN_LOOP_PWM_MAX, OPEN_LOOP_PWM_MAX);
}

int MotorController::getAppliedPWM(uint8_t idx) {
    return (idx < 3) ? _appliedPwm[idx] : 0;
}

// Signed PWM in wheel convention (+ = positive wheel direction, same as
// the kinematics). Applies the MOTORx_REVERSED flags. No deadband, no PID.
void MotorController::_applyPWM(uint8_t idx, int signedPwm) {
    signedPwm = constrain(signedPwm, -OPEN_LOOP_PWM_MAX, OPEN_LOOP_PWM_MAX);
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
        _pid[i].prev_error   = 0.0f;
        _rawPwm[i]           = 0;      // v4: also clears RAW mode output
        _appliedPwm[i]       = 0;
        _motor[i]->run(BRAKE);         // v4: immediate in every mode
        _motor[i]->setSpeed(0);
    }
    update();
}

void MotorController::hardStop() {
    for (uint8_t i = 0; i < 3; i++) {
        _pid[i] = {0.0f, 0.0f, 0.0f, (uint32_t)millis()};
        _rawPwm[i] = 0;
        _appliedPwm[i] = 0;
        _motor[i]->run(BRAKE);
        _motor[i]->setSpeed(0);
    }
}

float MotorController::getCurrentRPM(uint8_t motorIdx) {
    return (motorIdx < 3) ? _currentRPM[motorIdx] : 0.0f;
}

float MotorController::getPositionMM(uint8_t motorIdx) {
    if (motorIdx >= 3) return 0.0f;
    noInterrupts();
    long c = encCount[motorIdx];
    interrupts();
    return ((float)c / ENCODER_COUNTS_PER_REV) * WHEEL_CIRCUMFERENCE_MM;
}

long MotorController::getEncoderCount(uint8_t motorIdx) {
    if (motorIdx >= 3) return 0;
    noInterrupts();
    long c = encCount[motorIdx];
    interrupts();
    return c;
}

void MotorController::resetPositions() {
    noInterrupts();
    encCount[0] = encCount[1] = encCount[2] = 0;
    interrupts();
    _lastCount[0] = _lastCount[1] = _lastCount[2] = 0;
}

// ── Private ──────────────────────────────────────────────────

void MotorController::_applyOutput(uint8_t idx, float output) {
    const bool reversed[3] = {MOTOR1_REVERSED, MOTOR2_REVERSED, MOTOR3_REVERSED};
    if (reversed[idx]) output = -output;

    int pwm = (int)constrain(abs(output), 0, PID_OUTPUT_MAX);

    // Deadband only when motor is stopped — once spinning, allow any PWM
    // so PID can regulate low speeds precisely
    bool motorStopped = (abs(_currentRPM[idx]) < 5.0f);
    if (pwm > 0 && pwm < PWM_DEADBAND && motorStopped) {
        pwm = PWM_DEADBAND;
    }

    _motor[idx]->setSpeed(pwm);
    _motor[idx]->run(output >= 0.0f ? FORWARD : BACKWARD);
    // v4: telemetry, in wheel convention (undo the reversal applied above)
    int signedPwm = (output >= 0.0f) ? pwm : -pwm;
    _appliedPwm[idx] = reversed[idx] ? -signedPwm : signedPwm;
}

float MotorController::_runPID(uint8_t idx) {
    uint32_t now = millis();
    float dt = (now - _pid[idx].last_time_ms) / 1000.0f;
    _pid[idx].last_time_ms = now;
    if (dt < 0.001f) return 0.0f;

    float setpoint = _pid[idx].setpoint_rpm;
    float error = abs(setpoint) - abs(_currentRPM[idx]);

    _pid[idx].integral += error * dt;
    _pid[idx].integral  = constrain(_pid[idx].integral,
                                    -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);

    float derivative     = (error - _pid[idx].prev_error) / dt;
    _pid[idx].prev_error = error;

    // Feedforward: linear PWM estimate from target RPM.
    // N20 motors didn't need this (lower RPM = more counts per sample),
    // but 600RPM with 120cpr gives only ~9 counts/50ms at low speeds.
    // FF gets the motor close immediately; PID corrects the residual.
    float ff = (abs(setpoint) / MOTOR_MAX_RPM) * PID_OUTPUT_MAX;

    float correction = PID_KP * error + PID_KI * _pid[idx].integral + PID_KD * derivative;
    float output = ff + correction;

    // Apply sign from setpoint
    if (setpoint < 0.0f) output = -output;

    return constrain(output, -(float)PID_OUTPUT_MAX, (float)PID_OUTPUT_MAX);
}

void MotorController::_updateRPM() {
    uint32_t now  = millis();
    float    dtMs = (float)(now - _lastRPMTime);
    if (dtMs < 50.0f) return;  // Gate: min 50ms between samples

    _lastRPMTime = now;
    float dtMin  = dtMs / 60000.0f;

    for (uint8_t i = 0; i < 3; i++) {
        noInterrupts();
        long c = encCount[i];
        interrupts();
        long delta     = c - _lastCount[i];
        _lastCount[i]  = c;
        _currentRPM[i] = ((float)delta / ENCODER_COUNTS_PER_REV) / dtMin;
    }
}
