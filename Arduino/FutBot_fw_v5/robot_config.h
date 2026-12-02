#pragma once

// ═══════════════════════════════════════════════════════════
//  robot_config.h — Single source of truth
//  Motors: BEMONOC 25GA370 12V 600RPM
//  Wheels: 38mm double omni
//  Chassis: ~95mm center-to-wheel
// ═══════════════════════════════════════════════════════════

// ── Geometry ─────────────────────────────────────────────────
#define WHEEL_DIAMETER_MM       38.0f
#define WHEEL_RADIUS_MM         (WHEEL_DIAMETER_MM / 2.0f)
#define WHEEL_CIRCUMFERENCE_MM  (3.14159f * WHEEL_DIAMETER_MM)  // ~119.38 mm
#define ROBOT_RADIUS_MM         95.0f

#define WHEEL1_ANGLE_DEG        270.0f    // era 90 — rotado 180° (cámara = frente)
#define WHEEL2_ANGLE_DEG        30.0f     // era 210
#define WHEEL3_ANGLE_DEG        150.0f    // era 330

// ── Motor / Encoder ──────────────────────────────────────────
#define MOTOR_MAX_RPM           600.0f
#define MOTOR_REDUCTION         10.0f
#define ENCODER_PPR_MOTOR       12
// RISING only on pin A (×1) → 12 × 10 = 120 counts/rev
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR_MOTOR * (int)MOTOR_REDUCTION)

#define MAX_WHEEL_SPEED_MMS     (MOTOR_MAX_RPM / 60.0f * WHEEL_CIRCUMFERENCE_MM)

// ── Pins ─────────────────────────────────────────────────────
#define ENC1_A_PIN   3    // INT1
#define ENC1_B_PIN   24
#define ENC2_A_PIN   2    // INT0
#define ENC2_B_PIN   30
#define ENC3_A_PIN   18   // INT5
#define ENC3_B_PIN   38

#define MOTOR1_PORT  2    // Shield V2: M2
#define MOTOR2_PORT  3    // Shield V2: M3
#define MOTOR3_PORT  4    // Shield V2: M4

// ── PID ──────────────────────────────────────────────────────
// Feedforward handles the bulk of the PWM output.
// PID only corrects the residual — keep gains LOW.
// With 120cpr at 600RPM, a single 50ms sample has ~9 counts
// at low speeds — high gains amplify that quantization noise.
// v5: signed PID in PWM units per RPM, on top of the calibrated feedforward.
// Defaults are a starting point; the Pi sets the tuned gains at runtime.
#define PID_KP              0.4f
#define PID_KI              2.0f
#define PID_KD              0.002f
#define PID_SAMPLE_MS       20
#define PID_OUTPUT_MAX      255     // v5: full authority (was 150); runtime adjustable
#define PID_INTEGRAL_MAX    120.0f  // v5: integral limit in PWM units (runtime adjustable)
#define RPM_WINDOW_SAMPLES  5       // v5: RPM over 5 control periods = 100 ms
#define PWM_DEADBAND        45      // Minimum PWM to overcome static friction

// ── Test movement defaults ───────────────────────────────────
#define TEST_LINEAR_MMS     400.0f
#define TEST_ROTATE_RPS     2.0f
#define TEST_DIST_CM        10.0f

#define ROT_45_MS           491
#define ROT_90_MS           1081
#define ROT_180_MS          2162
#define ROT_360_MS          4323

#define TEST_LINEAR_MS      1500

// ── Serial ───────────────────────────────────────────────────
#define SERIAL_BAUD         115200
#define VELOCITY_TIMEOUT_MS 500     // Stop motors if no velocity cmd in this time
#define SERIAL_BUF_SIZE     64      // Buffer for incoming velocity commands

// ── Timers ───────────────────────────────────────────────────
#define MOTOR_CONTROL_MS    20
#define STATUS_REPORT_MS    200

// ── Motor inversion ──────────────────────────────────────────
#define MOTOR1_REVERSED     true   // 02-dic-2026: chasis nuevo, motor 1 cableado al reves (antes false)
#define MOTOR2_REVERSED     true
#define MOTOR3_REVERSED     false  // 02-dic-2026: chasis nuevo, motor 3 cableado al reves (antes true)

// ── BNO085 IMU (I2C, direct connection — no level shifter needed) ──
#define IMU_I2C_ADDR        0x4A
#define IMU_INIT_ATTEMPTS   5       // begin_I2C retries at boot (each with RST pulse)
#define IMU_RESET_PIN       7       // v3: BNO085 RST, driven open-drain (LOW or high-Z)
#define IMU_RESET_PULSE_MS  10
#define IMU_RESET_BOOT_MS   300     // wait after reset before talking I2C
#define IMU_STALE_MS        1000    // no orientation event for this long = stale
#define IMU_RECOVER_INTERVAL_MS 5000 // min time between runtime recoveries

// ── v4: open loop + telemetry ────────────────────────────────
#define OPEN_LOOP_DEFAULT_OFFSET 3.0f  // v5: measured 18-nov-2026 (wheels in the air)
#define OPEN_LOOP_DEFAULT_GAIN   0.42f // v5: PWM per RPM, measured 18-nov-2026
#define TELEMETRY_PERIOD_MS      20    // 50 Hz stream when enabled
#define IMU_REPORT_US            20000 // gyro, accel: 50 Hz
#define IMU_RV_REPORT_US         50000 // rotation vector (yaw): 20 Hz
#define EXT_BUF_SIZE             64    // buffer for {..} extended commands

// ── VL53L0X ToF distance sensor (I2C, front-mounted) ────────────
#define VL_I2C_ADDR          0x29
