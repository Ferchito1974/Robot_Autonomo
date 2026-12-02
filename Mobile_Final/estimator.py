"""
estimator.py - Wheel speeds (Kalman filter per wheel), orientation (Kalman fusion of gyroscope
and encoders) and odometry of the 3-wheel robot driven as a differential robot.

  * wheel angle from encoder counts -> constant-velocity Kalman filter -> wheel speed (Assignment 1);
  * body velocity with the omni forward kinematics: (vx, vy, w_enc) = A^-1 v_wheels;
  * orientation: Kalman filter with state [theta, omega] and two measurements of omega,
    the gyroscope (precise, does not see wheel slip) and the encoders (noisier, sees slip as
    rotation); theta is the integral of the fused omega;
  * world frame: X = forward direction at the start, Y = left, theta CCW.
"""
import math

import numpy as np

import config
import kinematics


class WheelKalman:
    """x = [angle, rate]; z = angle from counts (quantized)."""

    def __init__(self, accel_std=config.KF_ACCEL_STD, meas_std=config.KF_MEAS_STD):
        self.q, self.r = accel_std ** 2, meas_std ** 2
        self.x, self.P = None, np.diag([meas_std ** 2, 1.0])

    def step(self, z, dt):
        if self.x is None:
            self.x = np.array([z, 0.0])
            return 0.0
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        S = self.P[0, 0] + self.r
        K = self.P[:, 0] / S
        self.x = self.x + K * (z - self.x[0])
        self.P = self.P - np.outer(K, self.P[0, :])
        return self.x[1]


class HeadingKalman:
    """x = [theta, omega]. Prediction: constant omega (white angular acceleration).
    Measurements: z = omega_gyro (std KF_HEAD_GYRO_STD) and/or omega_enc (std KF_HEAD_ENC_STD)."""

    def __init__(self, acc_std=config.KF_HEAD_ACC_STD, gyro_std=config.KF_HEAD_GYRO_STD,
                 enc_std=config.KF_HEAD_ENC_STD):
        self.q, self.rg, self.re = acc_std ** 2, gyro_std ** 2, enc_std ** 2
        self.x = np.zeros(2)
        self.P = np.diag([1e-6, 1.0])

    def step(self, w_gyro, w_enc, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        for z, r in ((w_gyro, self.rg), (w_enc, self.re)):
            if z is None or not math.isfinite(z):
                continue
            S = self.P[1, 1] + r
            K = self.P[:, 1] / S
            self.x = self.x + K * (z - self.x[1])
            self.P = self.P - np.outer(K, self.P[1, :])
        return self.x[0], self.x[1]


class Estimator:
    def __init__(self, gyro_bias_dps=0.0, k_lin=1.0, k_rot=1.0, source="fused"):
        self.kf = [WheelKalman() for _ in range(3)]
        self.hkf = HeadingKalman()
        self.k_lin, self.k_rot, self.source = k_lin, k_rot, source
        self.bias = gyro_bias_dps
        self.x = self.y = self.th = 0.0
        self.th_enc = self.th_gyro = 0.0
        self.prev = self.enc0 = self.t0 = self.yaw0 = None
        self.yaw_unwrap = 0.0
        self.w_bno = 0.0                 # yaw rate from the BNO085 rotation vector (filtered)
        self.gyro_bad_n = 0              # consecutive samples where the gyroscope disagrees with both others
        self.gyro_rejected = 0           # total rejected samples (logged in the summary)
        self.freeze_xy = False           # robot blocked: the wheels slip, encoder translation is not real

    def step(self, s):
        if self.prev is None:
            self.enc0, self.t0, self.yaw0 = s.enc, s.t_ms, s.yaw_deg
        dt = 0.0 if self.prev is None else (s.t_ms - self.prev.t_ms) / 1000.0
        ang = [(s.enc[i] - self.enc0[i]) * 2 * math.pi / config.COUNTS_PER_REV for i in range(3)]
        wr = [self.kf[i].step(ang[i], dt if dt > 0 else config.DT) for i in range(3)]     # rad/s
        vw = [w * config.WHEEL_RADIUS_M for w in wr]
        vx, vy, w_enc = kinematics.body_velocity(vw, self.k_lin, self.k_rot)
        gyro_ok = s.gyro_age_ms <= config.IMU_MAX_AGE_MS
        w_gyro = math.radians(config.GYRO_Z_SIGN * (s.gyro[2] - self.bias)) if gyro_ok else float("nan")
        if self.prev is not None:                           # BNO085 fused yaw (logged, and used as a vote)
            dyaw = (s.yaw_deg - self.prev.yaw_deg + 180.0) % 360.0 - 180.0
            self.yaw_unwrap += dyaw
            if dt > 0:
                self.w_bno += 0.3 * (math.radians(dyaw) / dt - self.w_bno)
        # gyroscope sanity check (real 02-dic-2026: a run started with a frozen gyro value of ~73 deg/s
        # in the bias): the gyroscope is rejected when it disagrees with BOTH the encoders and the BNO yaw rate
        if gyro_ok:
            bad = abs(w_gyro - w_enc) > config.GYRO_VOTE_TOL and abs(w_gyro - self.w_bno) > config.GYRO_VOTE_TOL
            self.gyro_bad_n = self.gyro_bad_n + 1 if bad else 0
            if self.gyro_bad_n * config.DT >= config.GYRO_VOTE_S:
                gyro_ok = False
                self.gyro_rejected += 1
                w_gyro = float("nan")
        th_f, w_f = self.hkf.step(w_gyro if gyro_ok else None, w_enc, dt if dt > 0 else config.DT)
        if self.source == "gyro" and gyro_ok:
            w = w_gyro
        elif self.source == "encoders" or (self.source == "gyro" and not gyro_ok):
            w = w_enc
        else:
            w = w_f
        if dt > 0:
            mid = self.th + 0.5 * w * dt
            fwd, left = vy, -vx
            if not self.freeze_xy:
                self.x += (fwd * math.cos(mid) - left * math.sin(mid)) * dt
                self.y += (fwd * math.sin(mid) + left * math.cos(mid)) * dt
            self.th += w * dt
            self.th_enc += w_enc * dt
            if gyro_ok:
                self.th_gyro += w_gyro * dt
        self.prev = s
        rpm = [x * 60 / (2 * math.pi) for x in wr]
        return {"t": (s.t_ms - self.t0) / 1000.0, "dt": dt, "x": self.x, "y": self.y, "th": self.th,
                "th_enc": self.th_enc, "th_gyro": self.th_gyro, "th_kf": th_f, "th_bno": math.radians(self.yaw_unwrap),
                "v": vy, "v_lat": -vx, "w": w, "w_kf": w_f, "w_bno": self.w_bno, "gz_raw": s.gyro[2],
                "gyro_age": s.gyro_age_ms,
                "w_enc": w_enc, "w_gyro": w_gyro, "rpm1": rpm[0], "rpm2": rpm[1], "rpm3": rpm[2],
                "pwm1": s.pwm[0], "pwm2": s.pwm[1], "pwm3": s.pwm[2], "gyro_ok": int(gyro_ok)}


def gyro_bias(samples):
    vals = [s.gyro[2] for s in samples if s.gyro_age_ms <= config.IMU_MAX_AGE_MS]
    return float(np.mean(vals)) if vals else 0.0


def gyro_rest_check(samples):
    """None if the gyroscope looks sane at rest, else the reason. The BNO085 calibrates itself: its
    bias at rest is ~0.01 deg/s, so a large mean or spread means a frozen or wrong reading."""
    vals = np.array([s.gyro[2] for s in samples if s.gyro_age_ms <= config.IMU_MAX_AGE_MS])
    if len(vals) < 0.5 * len(samples):
        return "giroscopio sin datos en reposo"
    if abs(vals.mean()) > config.GYRO_BIAS_MAX_DPS or vals.std() > config.GYRO_REST_STD_DPS:
        return f"giroscopio inconsistente en reposo (media {vals.mean():.1f} deg/s, desv. {vals.std():.1f})"
    return None
