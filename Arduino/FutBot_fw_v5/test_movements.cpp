#include "test_movements.h"
#include <Arduino.h>

// ═══════════════════════════════════════════════════════════
//  test_movements.cpp
//  Ported from working N20 codebase — same _move() timing.
// ═══════════════════════════════════════════════════════════

TestMovements::TestMovements(MotorController* motors)
    : _motors(motors), _lastVelocityCmd(0), _velocityMode(false) {}

// ── Velocity protocol ─────────────────────────────────────

void TestMovements::parseVelocityCmd(const char* buf) {
    // Expected format: "vx,vy,omega" (the < and > are stripped by caller)
    // Can't use sscanf(%f) on AVR — it's not linked by default.
    char tmp[SERIAL_BUF_SIZE];
    strncpy(tmp, buf, SERIAL_BUF_SIZE - 1);
    tmp[SERIAL_BUF_SIZE - 1] = '\0';

    char* token = strtok(tmp, ",");
    if (!token) { Serial.println(F("[VEL] Parse error")); return; }
    float vx = atof(token);

    token = strtok(NULL, ",");
    if (!token) { Serial.println(F("[VEL] Parse error")); return; }
    float vy = atof(token);

    token = strtok(NULL, ",");
    if (!token) { Serial.println(F("[VEL] Parse error")); return; }
    float omega = atof(token);

    setVelocity(vx, vy, omega);
}

void TestMovements::setVelocity(float vx, float vy, float omega) {
    _velocityMode = true;
    _lastVelocityCmd = millis();
    _applyVelocity(vx, vy, omega);
    _motors->update();
}

void TestMovements::setRawPWM(int p1, int p2, int p3) {
    if (_motors->getMode() != MODE_RAW) _motors->setMode(MODE_RAW);
    _velocityMode = true;               // reuse timeout + "robot moving" flag
    _lastVelocityCmd = millis();
    _motors->setRawPWM(0, p1);
    _motors->setRawPWM(1, p2);
    _motors->setRawPWM(2, p3);
    _motors->update();
}

void TestMovements::setWheelRPM(float r1, float r2, float r3) {
    if (_motors->getMode() == MODE_RAW) _motors->setMode(MODE_CLOSED);
    _velocityMode = true;
    _lastVelocityCmd = millis();
    _motors->setSpeed(0, r1);
    _motors->setSpeed(1, r2);
    _motors->setSpeed(2, r3);
    _motors->update();
}

void TestMovements::updateVelocityMode() {
    if (!_velocityMode) return;
    _motors->update();
}

void TestMovements::checkTimeout() {
    if (!_velocityMode) return;

    if (millis() - _lastVelocityCmd > VELOCITY_TIMEOUT_MS) {
        _motors->stopAll();
        _velocityMode = false;
        Serial.println(F("[VEL] Timeout — stopped"));
    }
}

// ── Single-char commands ──────────────────────────────────

void TestMovements::processCommand(char cmd) {
    Serial.print(F("[CMD] ")); Serial.println(cmd);

    switch (cmd) {
        case 'f': moveForward();              break;
        case 'b': moveBackward();             break;
        case 'l': moveLeft();                 break;
        case 'r': moveRight();                break;
        case 'q': moveDiagonalFL();           break;
        case 'e': moveDiagonalFR();           break;
        case '1': rotateTime( 45, false);     break;
        case '2': rotateTime( 45, true);      break;
        case '3': rotateTime( 90, false);     break;
        case '4': rotateTime( 90, true);      break;
        case '5': rotateTime(180, false);     break;
        case '6': rotateTime(360, false);     break;
        case 'z': spinContinuous(false);      break;
        case 'Z': spinContinuous(true);       break;
        case 'd': moveDistance(TEST_DIST_CM, true);  break;
        case 'D': moveDistance(TEST_DIST_CM, false); break;
        case 's': stop();                     break;
        case 'p': printStatus();              break;
        case 'c': calibrateRotation();        break;
        case 'i': printSensorStatus();        break;
        default:
            Serial.println(F("[CMD] Unknown. f/b/l/r/q/e/1-6/z/Z/d/D/s/p/c/i"));
            break;
    }
}

// ── Linear movements ──────────────────────────────────────

void TestMovements::moveForward() {
    Serial.println(F("[MOV] Forward"));
    _motors->resetPositions();
    _move(0, TEST_LINEAR_MMS, 0, TEST_LINEAR_MS);
    Serial.print(F("[MOV] Distance M1 (mm): "));
    Serial.println(_motors->getPositionMM(0));
}

void TestMovements::moveBackward() {
    Serial.println(F("[MOV] Backward"));
    _move(0, -TEST_LINEAR_MMS, 0, TEST_LINEAR_MS);
}

void TestMovements::moveLeft() {
    Serial.println(F("[MOV] Strafe left"));
    _move(-TEST_LINEAR_MMS, 0, 0, TEST_LINEAR_MS);
}

void TestMovements::moveRight() {
    Serial.println(F("[MOV] Strafe right"));
    _move(TEST_LINEAR_MMS, 0, 0, TEST_LINEAR_MS);
}

void TestMovements::moveDiagonalFL() {
    Serial.println(F("[MOV] Diagonal forward-left"));
    float v = TEST_LINEAR_MMS * 0.707f;
    _move(-v, v, 0, TEST_LINEAR_MS);
}

void TestMovements::moveDiagonalFR() {
    Serial.println(F("[MOV] Diagonal forward-right"));
    float v = TEST_LINEAR_MMS * 0.707f;
    _move(v, v, 0, TEST_LINEAR_MS);
}

// ── Time-based rotations ──────────────────────────────────

void TestMovements::rotateTime(int angle_deg, bool clockwise) {
    Serial.print(F("[ROT] ")); Serial.print(angle_deg);
    Serial.println(clockwise ? F(" CW") : F(" CCW"));

    delay(200);  // Let motors settle before rotation

    uint32_t duration;
    switch (angle_deg) {
        case  45: duration = ROT_45_MS;  break;
        case  90: duration = ROT_90_MS;  break;
        case 180: duration = ROT_180_MS; break;
        case 360: duration = ROT_360_MS; break;
        default:
            duration = (uint32_t)((float)angle_deg / 360.0f * ROT_360_MS);
            break;
    }

    float omega = clockwise ? -TEST_ROTATE_RPS : TEST_ROTATE_RPS;
    _move(0, 0, omega, duration);
    Serial.println(F("[ROT] Done. Adjust ROT_360_MS if angle was off."));
}

// ── Continuous spin ───────────────────────────────────────

void TestMovements::spinContinuous(bool clockwise) {
    Serial.println(F("[SPIN] Running — send 's' to stop"));
    float omega = clockwise ? -TEST_ROTATE_RPS : TEST_ROTATE_RPS;

    uint32_t lastPrint = 0;
    uint32_t lastPID   = 0;

    while (true) {
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 's' || c == 'S') break;
        }

        uint32_t now = millis();
        if (now - lastPID >= MOTOR_CONTROL_MS) {
            lastPID = now;
            _applyVelocity(0, 0, omega);
            _motors->update();
        }

        if (now - lastPrint >= 300) {
            lastPrint = now;
            Serial.print(F("ENC: "));
            Serial.print(_motors->getEncoderCount(0)); Serial.print(F(" | "));
            Serial.print(_motors->getEncoderCount(1)); Serial.print(F(" | "));
            Serial.println(_motors->getEncoderCount(2));
        }
    }
    stop();
}

// ── Calibration ───────────────────────────────────────────

void TestMovements::calibrateRotation() {
    Serial.println(F("=== Rotation calibration (360) ==="));
    Serial.println(F("Mark start position. Spinning in 1s..."));
    delay(200);

    uint32_t start = millis();
    _move(0, 0, TEST_ROTATE_RPS, ROT_360_MS);
    uint32_t elapsed = millis() - start;

    Serial.println(F("Done. Was it exactly 360?"));
    Serial.print(F("  ROT_360_MS = ")); Serial.println(ROT_360_MS);
    Serial.print(F("  Actual ms  = ")); Serial.println(elapsed);
    Serial.println(F("  Over-rotated → decrease ROT_360_MS"));
    Serial.println(F("  Under-rotated → increase ROT_360_MS"));
}

// ── Distance-based move (encoder closed-loop) ─────────────

void TestMovements::moveDistance(float cm, bool forward) {
    float targetMM = cm * 10.0f;
    long targetCounts = (long)((targetMM / WHEEL_CIRCUMFERENCE_MM)
                               * ENCODER_COUNTS_PER_REV);

    Serial.print(F("[DIST] Target: ")); Serial.print(cm);
    Serial.print(F(" cm = ")); Serial.print(targetCounts);
    Serial.println(F(" counts"));

    _motors->resetPositions();

    float fullSpeed = forward ? TEST_LINEAR_MMS : -TEST_LINEAR_MMS;

    // Deceleration zone: last 30% of distance, speed ramps down
    // to 25% of full speed. Prevents overshoot from inertia.
    float decelStart = targetCounts * 0.70f;
    float minSpeedFrac = 0.25f;

    uint32_t lastPID   = 0;
    uint32_t timeoutMs = (uint32_t)(cm * 100) + 3000;
    uint32_t start     = millis();

    while (millis() - start < timeoutMs) {
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 's' || c == 'S') { stop(); return; }
        }

        long c2 = abs(_motors->getEncoderCount(1));
        long c3 = abs(_motors->getEncoderCount(2));
        long avgCounts = (c2 + c3) / 2;

        if (avgCounts >= targetCounts) break;

        // Compute speed: full until decelStart, then ramp down linearly
        float vy = fullSpeed;
        if (avgCounts > decelStart) {
            float remaining = (float)(targetCounts - avgCounts);
            float decelZone = (float)(targetCounts - (long)decelStart);
            float frac = remaining / decelZone;  // 1.0 → 0.0
            frac = minSpeedFrac + frac * (1.0f - minSpeedFrac);
            vy = fullSpeed * frac;
        }

        uint32_t now = millis();
        if (now - lastPID >= MOTOR_CONTROL_MS) {
            lastPID = now;
            _applyVelocity(0, vy, 0);
            _motors->update();
        }
    }

    stop();

    float dist2 = abs(_motors->getPositionMM(1));
    float dist3 = abs(_motors->getPositionMM(2));
    float avg   = (dist2 + dist3) / 2.0f;

    Serial.print(F("[DIST] Result: ")); Serial.print(avg, 1);
    Serial.print(F(" mm (target ")); Serial.print(targetMM, 1);
    Serial.print(F(", error ")); Serial.print(avg - targetMM, 1);
    Serial.println(F(" mm)"));
}

// ── Status / Stop ─────────────────────────────────────────

void TestMovements::printStatus() {
    Serial.println(F("──────────────────────────────────"));
    for (uint8_t i = 0; i < 3; i++) {
        Serial.print(F("M")); Serial.print(i + 1);
        Serial.print(F(": RPM=")); Serial.print(_motors->getCurrentRPM(i), 1);
        Serial.print(F("  Enc=")); Serial.print(_motors->getEncoderCount(i));
        Serial.print(F("  Pos=")); Serial.print(_motors->getPositionMM(i), 1);
        Serial.println(F(" mm"));
    }
    Serial.println(F("──────────────────────────────────"));
}

void TestMovements::printSensorStatus() {
    Serial.println(F("──────────────────────────────────"));
    Serial.print(F("IMU (S3, orientation): "));
    if (imu.isReady()) {
        Serial.print(F("Yaw=")); Serial.print(imu.getYaw(), 1);
        Serial.print(F("  Pitch=")); Serial.print(imu.getPitch(), 1);
        Serial.print(F("  Roll=")); Serial.print(imu.getRoll(), 1);
        Serial.print(F("  Acc=")); Serial.print(imu.getAccuracy());
        // v3: age of last orientation event — large value = frozen data
        Serial.print(F("  Age=")); Serial.print(imu.getAgeMs());
        Serial.print(F("ms  Rec=")); Serial.println(imu.getRecoveries());
    } else {
        Serial.print(imu.isFound() ? F("not ready (no data yet)") : F("not found"));
        Serial.print(F("  Rec=")); Serial.println(imu.getRecoveries());
    }

    Serial.print(F("Gyro (S4, angular rate): "));
    if (imu.gyroReady()) {
        Serial.print(F("X=")); Serial.print(imu.getGyroX(), 1);
        Serial.print(F("  Y=")); Serial.print(imu.getGyroY(), 1);
        Serial.print(F("  Z=")); Serial.print(imu.getGyroZ(), 1);
        Serial.println(F(" deg/s"));
    } else {
        Serial.println(F("not ready"));
    }

    Serial.print(F("ToF (S1, front distance): "));
    if (frontTOF.isReady()) {
        float d = frontTOF.getDistanceMM();
        if (d < 0) {
            Serial.println(F("timeout (no valid reading yet)"));
        } else {
            Serial.print(d, 0); Serial.println(F(" mm"));
        }
    } else {
        Serial.println(F("not ready / not found"));
    }
    Serial.println(F("──────────────────────────────────"));
}

void TestMovements::stop() {
    _motors->stopAll();
    _velocityMode = false;
    Serial.println(F("[MOV] Stopped."));
}

// ── Private ───────────────────────────────────────────────

void TestMovements::_move(float vx, float vy, float omega, uint32_t duration_ms) {
    uint32_t start   = millis();
    uint32_t lastPID = 0;

    while (millis() - start < duration_ms) {
        if (Serial.available()) {
            char c = Serial.read();
            if (c == 's' || c == 'S') { stop(); return; }
        }

        // Only touch motors every MOTOR_CONTROL_MS — identical to N20 codebase.
        // Between cycles, motors hold their last PWM undisturbed.
        uint32_t now = millis();
        if (now - lastPID >= MOTOR_CONTROL_MS) {
            lastPID = now;
            _applyVelocity(vx, vy, omega);
            _motors->update();
        }
    }
    stop();
}

void TestMovements::_applyVelocity(float vx, float vy, float omega) {
    WheelSpeeds ws = inverseKinematics(vx, vy, omega);
    _motors->setSpeed(0, ws.w1);
    _motors->setSpeed(1, ws.w2);
    _motors->setSpeed(2, ws.w3);
}
