"""
config.py - Constants of AMR Final Test Unit 3: orientation (heading) control and trajectory
tracking (line, circle, square) with the 3-wheel FutBot Omni driven as a differential robot.

Cascade:
  heading controller (P or PID, 50 Hz, Python)  -> omega reference
  differential kinematics (v, omega)            -> wheel speed references
  wheel speed controllers (Assignment 1, PID + feedforward, 50 Hz, Python) -> PWM
The Arduino (firmware FutBot_fw_v5) only reads the sensors and applies raw PWM ({PWM,p1,p2,p3}).
"""
import math

# ── Serial link ──────────────────────────────────────────────────────────
PORT = "/dev/ttyACM0"
BAUD = 115200
FIRMWARE = "FutBot_fw_v5"         # re-flashed 02-dic-2026 with the motor directions of the new chassis

# ── Geometry (firmware robot_config.h) ───────────────────────────────────
WHEEL_DIAMETER_M = 0.038          # firmware value; the real/odometry ratio is absorbed by k_lin
WHEEL_RADIUS_M = WHEEL_DIAMETER_M / 2.0
COUNTS_PER_REV = 120
L_M = 0.095                       # center to wheel
WHEEL_ANGLES_DEG = (270.0, 30.0, 150.0)   # wheel 1 rear, 2 front-right, 3 front-left
WHEEL_ANGLES_RAD = tuple(math.radians(a) for a in WHEEL_ANGLES_DEG)

# ── Motors ───────────────────────────────────────────────────────────────
MOTOR_K_RPM_PER_PWM = 2.35
MOTOR_TAU_S = 0.030
PWM_MAX = 255
# Feedforward defaults (U3 floor calibration, old chassis). Recalibrate with "Calibrar en el piso".
FF_OFFSET_PWM = (5.7, 7.3, 9.9)
FF_K_RPM_PER_PWM = (2.336, 2.224, 2.231)

# ── Wheel speed controllers (Assignment 1, retained) ────────────────────
DT = 0.02
GAINS = {
    "P":   {"kp": 0.4, "ki": 0.0, "kd": 0.0, "ff": True},
    "PID": {"kp": 0.3, "ki": 4.0, "kd": 0.0, "ff": True},
}
WHEEL_CTRL = "PID"                # used in every run of this assignment
I_MAX_PWM = 120.0
START_PWM = 35.0
START_RPM = 3.0

# ── Heading controller (this assignment) ────────────────────────────────
#   e = wrap(theta_ref - theta)          theta_ref = integral of the trajectory omega
#   omega_cmd = omega_traj (feedforward, optional) + Kp e + Ki int(e) + Kd de/dt
#   de/dt = omega_traj - omega_measured (gyroscope): no derivative kick, no noise from differencing
HEAD_GAINS = {
    "none": {"kp": 0.0, "ki": 0.0, "kd": 0.0},          # open loop: omega_cmd = omega_traj (as Assignment 1)
    "P":    {"kp": 3.0, "ki": 0.0, "kd": 0.0},
    "PID":  {"kp": 3.0, "ki": 2.0, "kd": 0.20},     # sim sweep 02-dic: kd 0.2 lowers the peak, ki recovers the lateral offset
}
HEAD_FF = True                    # add the trajectory omega to the controller output
W_CORR_MAX = 2.5                  # rad/s, limit of the correction (Kp e + I + D)
HEAD_I_MAX = 1.0                  # rad/s, limit of the integral term
SETTLE_S = 0.6                    # after the reference ends the heading loop stays on (v = 0) this long

# Recovery (robot blocked, pushed or held): the reference pauses and resumes where it stopped
E_TH_PAUSE = math.radians(25.0)   # heading error that pauses the reference
E_TH_RESUME = math.radians(8.0)   # ... and resumes it
E_POS_PAUSE = 0.12                # m, position error that pauses (diff: along the heading; omni: distance)
E_POS_RESUME = 0.05
# Blocked robot (held by hand or against an obstacle): the wheels need much more PWM than the
# feedforward predicts for the measured speed. Real 02-dic-2026: free running 10-50 (sum of the three
# wheels), start transient up to ~150, held 270-360.
BLOCK_EXCESS_PWM = 180.0
BLOCK_S = 0.25                    # excess this long -> blocked (pause + freeze translation odometry)
BLOCK_RELEASE_S = 0.6             # no excess this long -> released
SCALE_RATE = 2.0                  # 1/s, the reference speed scale goes 1 -> 0 (or back) in 0.5 s
# Position correction (optional, on by default)
K_ALONG = 2.0                     # 1/s, differential: v += K_ALONG e_along
K_LAT = 12.0                      # 1/m^2, differential: w += v_ref K_LAT e_lateral (Kanayama)
W_LAT_MAX = 1.5                   # rad/s
K_POS_OMNI = 2.5                  # 1/s, omni: world velocity += K_POS_OMNI (p_ref - p)
POS_CORR_MAX = 0.25               # m/s, limit of the position correction speed

# Disturbance (optional): extra yaw rate added to the wheel references only (the controller does not
# know it), like a push. Used to show that the closed loop corrects the heading.
DIST = {"t": 1.2, "dur": 0.3, "w": 2.0}     # s, s, rad/s -> about 34 deg of heading error

# ── Trajectories (defaults, editable in the interface) ──────────────────
TRAJ = {
    "line":   {"v": 0.30, "distance": 1.0},
    "circle": {"v": 0.30, "radius": 0.40, "turns": 1.0},
    "square": {"v": 0.30, "side": 0.60, "w_turn": 2.0},
    "spin":   {"w": 3.0, "turns": 2.0},
}
PROFILES = [
    {"name": "1 Lento",  "v": 0.20, "acc": 0.6},
    {"name": "2 Base",   "v": 0.30, "acc": 0.8},
    {"name": "3 Medio",  "v": 0.45, "acc": 1.0},
    {"name": "4 Rápido", "v": 0.60, "acc": 1.2},
]
ACC_MAX = 0.8
ALPHA_MAX = 6.0
REST_BEFORE_S = 1.5
REST_AFTER_S = 1.0

CAL_RPM = (80.0, 160.0)
CAL_HOLD_S = 1.6

# k_rot: real rotation / wheel-kinematics rotation. New chassis 02-dic-2026: gyro/encoders = 1.01
# k_lin: real distance / wheel-kinematics distance (U3, tape: 1.06; wheel size, not chassis)
K_ROT = 1.0
K_LIN = 1.06
FF_LOOKAHEAD_S = 0.10
S_CURVE = 1.0

# Orientation estimate: Kalman filter [theta, omega] fed with omega_gyro and omega_encoders
HEADING_SOURCES = ("fused", "gyro", "encoders")
KF_HEAD_ACC_STD = 30.0            # rad/s^2, angular acceleration (process noise)
KF_HEAD_GYRO_STD = 0.03           # rad/s, gyroscope (BNO085, bias removed at rest)
KF_HEAD_ENC_STD = 0.30            # rad/s, encoders (wheel slip, quantization)
# Gyroscope protection (real 02-dic-2026: one run got a gyro bias of ~73 deg/s, robot at rest)
GYRO_BIAS_MAX_DPS = 2.0           # rest: |mean| above this -> the run does not start
GYRO_REST_STD_DPS = 1.5           # rest: spread above this -> robot not still / bad reading
GYRO_VOTE_TOL = 0.8               # rad/s; gyro rejected if it disagrees with encoders AND BNO yaw rate
GYRO_VOTE_S = 0.2                 # ... for this long

EDITABLE = {"s_curve": S_CURVE, "heading_source": "fused", "ff_lookahead": FF_LOOKAHEAD_S, "k_rot": K_ROT,
            "k_lin": K_LIN, "acc_max": ACC_MAX, "alpha_max": ALPHA_MAX, "start_pwm": START_PWM, "i_max": I_MAX_PWM,
            "rest_before_s": REST_BEFORE_S, "ff_offset": list(FF_OFFSET_PWM), "ff_k": list(FF_K_RPM_PER_PWM)}

# ── Safety ───────────────────────────────────────────────────────────────
TELEMETRY_TIMEOUT_S = 0.30
REVERSE_PWM, REVERSE_RPM, REVERSE_S = 100, 100, 0.15
SAT_ABORT_S = 1.0
MAX_COUNTS_PER_SAMPLE = 60
MAX_RUN_TIME_S = 60.0
MIN_V, MAX_V = 0.05, 0.80
IMU_MAX_AGE_MS = 150
GYRO_Z_SIGN = -1.0                # IMU mounted upside down

KF_ACCEL_STD = 2.0
KF_MEAS_STD = (2 * math.pi / COUNTS_PER_REV) / math.sqrt(12)

WEB_HOST = "0.0.0.0"
WEB_PORT = 5003                   # 5000 odometry, 5001 PID project, 5002 U3
