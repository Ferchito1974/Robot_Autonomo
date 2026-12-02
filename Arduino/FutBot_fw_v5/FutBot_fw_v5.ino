// FutBot_fw_v4.ino — 3-wheel omni soccer robot
// v2 (2026-11-18): IMU init retry + no reboot loop if IMU missing;
//                  encoder sign fix for M1 and M3.
// v3 (2026-11-18): BNO085 RST on D7 (open-drain), Age in 'i' report,
//                  automatic IMU recovery while the robot is stopped.
// v4 (2026-11-18): open-loop mode (no PID), raw PWM calibration mode,
//                  50 Hz telemetry with encoders + gyro + accel, {..} cmds.
// v5 (2026-11-23): signed wheel PID with calibrated feedforward, runtime
//                  gains/limits, PWM up to 255, wheel RPM command {W,..},
//                  PID debug stream {DBG,..} (PID trajectory-tracking project).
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
    Serial.println(F("  Firmware: FutBot_fw_v5"));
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

// ── v4: extended commands {NAME,arg,...} and telemetry ───────
static char extBuf[EXT_BUF_SIZE];
static uint8_t extBufIdx = 0;
static bool inExtCmd = false;
static bool telemetryOn = false;
static uint16_t telemetryPeriod = TELEMETRY_PERIOD_MS;
static uint32_t lastTelemetry = 0;
static bool debugOn = false;                 // v5: PID debug stream
static uint16_t debugPeriod = 100;
static uint32_t lastDebug = 0;

// v5 debug line (x10 integers):
// D,ms,sp1,sp2,sp3,rpm1,rpm2,rpm3,ff2,p2,i2,d2,ff3,p3,i3,d3
static void sendDebug() {
    Serial.print(F("D,")); Serial.print(millis());
    for (uint8_t i = 0; i < 3; i++) { Serial.print(','); Serial.print((long)(motors.getSetpointRPM(i) * 10)); }
    for (uint8_t i = 0; i < 3; i++) { Serial.print(','); Serial.print((long)(motors.getCurrentRPM(i) * 10)); }
    for (uint8_t i = 1; i < 3; i++) {
        const PIDState& p = motors.pid(i);
        Serial.print(','); Serial.print((long)(p.last_ff * 10));
        Serial.print(','); Serial.print((long)(p.last_p * 10));
        Serial.print(','); Serial.print((long)(p.last_i * 10));
        Serial.print(','); Serial.print((long)(p.last_d * 10));
    }
    Serial.println();
}

// Cap ages so they print short; 9999 = never received / very old
static uint16_t capAge(uint32_t a) { return a > 9999UL ? 9999 : (uint16_t)a; }

// One telemetry line, integers only (short, fast to print):
// T,ms,enc1,enc2,enc3,pwm1,pwm2,pwm3,gx,gy,gz,ax,ay,az,yaw,gyroAge,accAge,yawAge,mode
//   gx..gz: deg/s x100 (sensor frame)   ax..az: m/s^2 x100 (sensor frame, with gravity)
//   yaw: deg x100 (fused, 0-36000)      ages: ms since last IMU event
//   pwm: signed PWM applied, wheel convention   mode: 0 closed, 1 open, 2 raw
static void sendTelemetry() {
    Serial.print(F("T,"));
    Serial.print(millis());                          Serial.print(',');
    Serial.print(motors.getEncoderCount(0));         Serial.print(',');
    Serial.print(motors.getEncoderCount(1));         Serial.print(',');
    Serial.print(motors.getEncoderCount(2));         Serial.print(',');
    Serial.print(motors.getAppliedPWM(0));           Serial.print(',');
    Serial.print(motors.getAppliedPWM(1));           Serial.print(',');
    Serial.print(motors.getAppliedPWM(2));           Serial.print(',');
    Serial.print((long)(imu.getGyroX() * 100.0f));   Serial.print(',');
    Serial.print((long)(imu.getGyroY() * 100.0f));   Serial.print(',');
    Serial.print((long)(imu.getGyroZ() * 100.0f));   Serial.print(',');
    Serial.print((long)(imu.getAccX() * 100.0f));    Serial.print(',');
    Serial.print((long)(imu.getAccY() * 100.0f));    Serial.print(',');
    Serial.print((long)(imu.getAccZ() * 100.0f));    Serial.print(',');
    Serial.print((long)(imu.getYaw() * 100.0f));     Serial.print(',');
    Serial.print(capAge(imu.getGyroAgeMs()));        Serial.print(',');
    Serial.print(capAge(imu.getAccAgeMs()));         Serial.print(',');
    Serial.print(capAge(imu.getAgeMs()));            Serial.print(',');
    Serial.println((int)motors.getMode());
}

// Parses "NAME,a,b,..." (braces already stripped). Replies with [EXT] lines.
static void handleExtCmd(char* buf) {
    char* name = strtok(buf, ",");
    if (!name) return;
    float a[6]; uint8_t n = 0;
    char* tok;
    while (n < 6 && (tok = strtok(NULL, ",")) != NULL) a[n++] = atof(tok);

    if (strcmp(name, "OL") == 0 && n >= 1) {
        test.stop();                                  // never switch mode while moving
        motors.setMode(a[0] > 0.5f ? MODE_OPEN : MODE_CLOSED);
        Serial.print(F("[EXT] mode=")); Serial.println((int)motors.getMode());
    } else if (strcmp(name, "CAL") == 0 && n >= 6) {
        for (uint8_t i = 0; i < 3; i++) motors.setCalibration(i, a[2 * i], a[2 * i + 1]);
        Serial.println(F("[EXT] cal ok"));
    } else if (strcmp(name, "PWM") == 0 && n >= 3) {
        test.setRawPWM((int)a[0], (int)a[1], (int)a[2]);   // no reply: sent at high rate
    } else if (strcmp(name, "W") == 0 && n >= 3) {
        test.setWheelRPM(a[0], a[1], a[2]);              // no reply: sent at high rate
    } else if (strcmp(name, "GAIN") == 0 && n >= 4) {
        motors.setGains(a[0], a[1], a[2], a[3]);
        motors.printConfig();
    } else if (strcmp(name, "LIM") == 0 && n >= 2) {
        motors.setLimits((int)a[0], (int)a[1]);
        motors.printConfig();
    } else if (strcmp(name, "FF") == 0 && n >= 1) {
        motors.setFeedforward(a[0] > 0.5f);
        motors.printConfig();
    } else if (strcmp(name, "CFG") == 0) {
        motors.printConfig();
    } else if (strcmp(name, "DBG") == 0 && n >= 1) {
        debugOn = a[0] > 0.5f;
        if (n >= 2 && a[1] >= 20.0f) debugPeriod = (uint16_t)a[1];
        Serial.print(F("[EXT] dbg=")); Serial.println(debugOn);
    } else if (strcmp(name, "TEL") == 0 && n >= 1) {
        telemetryOn = a[0] > 0.5f;
        if (n >= 2 && a[1] >= 10.0f) telemetryPeriod = (uint16_t)a[1];
        Serial.print(F("[EXT] tel=")); Serial.print(telemetryOn);
        Serial.print(F(" period=")); Serial.println(telemetryPeriod);
    } else {
        Serial.println(F("[EXT] unknown or bad args"));
    }
}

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

    // v4: periodic telemetry stream
    if (telemetryOn && millis() - lastTelemetry >= telemetryPeriod) {
        lastTelemetry = millis();
        sendTelemetry();
    }
    if (debugOn && millis() - lastDebug >= debugPeriod) {
        lastDebug = millis();
        sendDebug();
    }

    while (Serial.available()) {
        char c = Serial.read();

        // v4: extended command {NAME,args}
        if (c == '{') { inExtCmd = true; extBufIdx = 0; continue; }
        if (inExtCmd) {
            if (c == '}' || c == '\n') {
                extBuf[extBufIdx] = '\0';
                handleExtCmd(extBuf);
                inExtCmd = false;
            } else if (extBufIdx < EXT_BUF_SIZE - 1) {
                extBuf[extBufIdx++] = c;
            }
            continue;
        }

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
            Serial.println(F("Ext: {OL,0|1} {CAL,o1,g1,o2,g2,o3,g3} {PWM,p1,p2,p3} {TEL,0|1[,ms]}"));
            Serial.println(F("v5: {W,r1,r2,r3} {GAIN,kp,ki,kd,imax} {LIM,pwmMax,deadband} {FF,0|1} {CFG} {DBG,0|1[,ms]}"));
            continue;
        }
        test.processCommand(c);
    }
}
