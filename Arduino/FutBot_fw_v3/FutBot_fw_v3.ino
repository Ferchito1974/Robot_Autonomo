// FutBot_fw_v3.ino — 3-wheel omni soccer robot
// v2 (2026-11-18): IMU init retry + no reboot loop if IMU missing;
//                  encoder sign fix for M1 and M3.
// v3 (2026-11-18): BNO085 RST on D7 (open-drain), Age in 'i' report,
//                  automatic IMU recovery while the robot is stopped.
// Arduino Mega 2560 + Adafruit Motor Shield V2
// Copa FutBotMX 2026

#include <Wire.h>
#include <Adafruit_MotorShield.h>
#include "robot_config.h"
#include "kinematics.h"
#include "motor_controller.h"
#include "test_movements.h"
#include "imu.h"
#include "distance_sensor.h"

TestMovements test(&motors);

// Startup sequence: each char is a command with SEQUENCE_PAUSE_MS between them.
// Example: "fb36" = forward, backward, rotate 90 CCW, rotate 360
// Leave "" for no auto-sequence.
const char SEQUENCE[] = "";
const uint16_t SEQUENCE_PAUSE_MS = 500;

void runSequence(const char* seq) {
    uint16_t len = strlen(seq);
    if (len == 0) return;

    Serial.print(F("Sequence: ")); Serial.print(len); Serial.println(F(" commands"));
    for (uint16_t i = 0; i < len; i++) {
        Serial.print(F("[")); Serial.print(i + 1);
        Serial.print(F("/")); Serial.print(len);
        Serial.print(F("] '")); Serial.print(seq[i]); Serial.println(F("'"));

        test.processCommand(seq[i]);

        if (i < len - 1) delay(SEQUENCE_PAUSE_MS);
    }
    Serial.println(F("Sequence: complete"));
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    while (!Serial) { ; }

    Serial.println(F("========================================"));
    Serial.println(F("  FutBot Omni — Copa FutBotMX 2026"));
    Serial.println(F("  Mega 2560 + Shield V2 (M2/M3/M4)"));
    Serial.println(F("  Firmware: FutBot_fw_v3"));
    Serial.println(F("========================================"));

    Serial.print(F("Wheels: ")); Serial.print(WHEEL_DIAMETER_MM, 0);
    Serial.print(F("mm, R=")); Serial.print(ROBOT_RADIUS_MM, 0); Serial.println(F("mm"));
    Serial.print(F("Encoder: ")); Serial.print(ENCODER_COUNTS_PER_REV);
    Serial.print(F(" cpr, Max: ")); Serial.print(MOTOR_MAX_RPM, 0); Serial.println(F(" RPM"));
    Serial.print(F("PID: Kp=")); Serial.print(PID_KP, 2);
    Serial.print(F(" Ki=")); Serial.print(PID_KI, 2);
    Serial.print(F(" Kd=")); Serial.println(PID_KD, 3);
    Serial.print(F("Output max: ")); Serial.print(PID_OUTPUT_MAX);
    Serial.print(F(", Deadband: ")); Serial.println(PWM_DEADBAND);
    Serial.println();

    motors.begin();

    // Sensors — I2C already active via motors.begin() (Adafruit_MotorShield calls Wire.begin())
    imu.begin();
    frontTOF.begin();

    // Run startup sequence
    Serial.print(F("Sequence: \""));  Serial.print(SEQUENCE);
    Serial.print(F("\" (len=")); Serial.print(strlen(SEQUENCE)); Serial.println(F(")"));
    if (strlen(SEQUENCE) > 0) {
        runSequence(SEQUENCE);
        Serial.println();
    }

    Serial.println(F("Ready — send command ('?' for help)"));
}

// Buffer for velocity commands
static char velBuf[SERIAL_BUF_SIZE];
static uint8_t velBufIdx = 0;
static bool inVelCmd = false;

void loop() {
    // Keep PID running in velocity mode — without this, motors
    // only get one update() call per velocity command and drift.
    test.updateVelocityMode();

    // Safety timeout: stop if Pi stops sending velocity commands
    test.checkTimeout();

    // Update sensors — non-blocking, safe to call every loop iteration
    imu.update();
    frontTOF.update();

    // v3: IMU recovery blocks ~0.5 s, so only when no velocity command is active
    if (!test.isVelocityMode()) imu.recoverIfNeeded();

    while (Serial.available()) {
        char c = Serial.read();

        if (c == '<') {
            inVelCmd = true;
            velBufIdx = 0;
            continue;
        }

        if (inVelCmd) {
            if (c == '>' || c == '\n') {
                velBuf[velBufIdx] = '\0';
                test.parseVelocityCmd(velBuf);
                inVelCmd = false;
                velBufIdx = 0;
            } else if (velBufIdx < SERIAL_BUF_SIZE - 1) {
                velBuf[velBufIdx++] = c;
            }
            continue;
        }

        if (c == '\n' || c == '\r') continue;
        if (c == '?') {
            Serial.println(F("Chars: f/b/l/r q/e 1-6 z/Z d/D s p c i"));
            Serial.println(F("Velocity: <vx,vy,omega>"));
            continue;
        }
        test.processCommand(c);
    }
}
