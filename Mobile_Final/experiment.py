"""
experiment.py - One experiment: rest (gyro bias) -> trajectory with heading control -> log.

Runs inside the telemetry callback (50 Hz). Every telemetry line gives:
  1. estimate: wheel speeds (Kalman), orientation (Kalman gyro + encoders), odometry (x, y)
  2. reference: v_ref, w_ref of the trajectory; theta_ref = integral of w_ref
  3. heading controller: e = wrap(theta_ref - theta); w_cmd = w_ref (FF) + Kp e + Ki int(e) + Kd de/dt
  4. differential kinematics: (v_ref, w_cmd) -> wheel RPM references
  5. wheel controllers (Assignment 1, PID + FF) -> PWM {PWM,p1,p2,p3}
Safety: STOP, telemetry lost, encoder jump, wheel against its PWM, saturation, time limit.
The firmware also stops the motors by itself if no command arrives for 500 ms.
"""
import csv
import json
import math
import os
import threading
import time

import numpy as np

import config
import controller
import estimator
import kinematics
import settings
import trajectories

BASE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(BASE, "runs")
os.makedirs(RUNS, exist_ok=True)

COLS = ["t", "tau", "scale", "paused", "blocked", "excess", "v_ref", "v_cmd", "w_ref", "w_cmd", "w_corr", "w_lat", "w_dist", "e_th", "th_ref",
        "e_x", "e_y", "e_al", "e_lat", "vx_ref", "vy_ref", "hp", "hi", "hd",
        "v", "v_lat", "w", "w_kf", "w_enc", "w_gyro", "x", "y", "th", "th_kf", "th_enc", "th_gyro", "th_bno",
        "x_ideal", "y_ideal", "ref1", "ref2", "ref3", "rpm1", "rpm2", "rpm3", "u1", "u2", "u3",
        "pwm1", "pwm2", "pwm3", "gyro_ok", "w_bno", "gz_raw", "gyro_age"]


def wrap(a):
    """Angle to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def save_json(p, d):
    with open(p, "w") as f:
        json.dump(d, f, indent=2, allow_nan=False, default=float)


def load_json(p):
    if os.path.exists(p):
        with open(p) as f:
            return json.load(f)
    return None


def _finite(o):
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _finite(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_finite(v) for v in o]
    return o


class HeadingController:
    """P / PID heading controller. Output: correction of the yaw rate [rad/s]."""

    def __init__(self, kp, ki=0.0, kd=0.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i = 0.0
        self.terms = (0.0, 0.0, 0.0)

    def step(self, e, de, dt):
        i_new = max(-config.HEAD_I_MAX, min(config.HEAD_I_MAX, self.i + self.ki * e * dt))
        p, d = self.kp * e, self.kd * de
        u = p + i_new + d
        if abs(u) < config.W_CORR_MAX or (u > 0) != (e > 0):     # anti-windup
            self.i = i_new
        self.terms = (p, self.i, d)
        return max(-config.W_CORR_MAX, min(config.W_CORR_MAX, p + self.i + d))


class Experiment:
    def __init__(self, link, kind, params, head, hgains, head_ff=True, dist=False, label="", demo=False, acc=None,
                 mode="diff", recover=True, pos_corr=True):
        self.link, self.kind, self.params = link, kind, dict(params)
        self.head, self.hgains, self.head_ff, self.dist = head, dict(hgains), bool(head_ff), bool(dist)
        self.mode, self.recover, self.pos_corr = mode, bool(recover), bool(pos_corr)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.run_id = f"{'demo_' if demo else ''}{kind}_{'omni_' if mode == 'omni' else ''}{head}{'_dist' if dist else ''}_{stamp}"
        self.label = label or f"{kind} {head}"
        self.dir = os.path.join(RUNS, self.run_id)
        self.phase = "rest"
        self.result = ""
        self.rows, self.rest = [], []
        self.st = settings.load()
        if acc is not None:
            self.st["acc_max"] = float(acc)
        self.rev_n, self.sat_n = [0, 0, 0], [0, 0, 0]
        smooth = self.st["s_curve"] >= 0.5
        self.ref = (trajectories.OmniReference(kind, params, self.st["acc_max"], smooth) if mode == "omni" else
                    trajectories.Reference(kind, params, self.st["acc_max"], self.st["alpha_max"], smooth))
        self.tau, self.scale, self.paused, self.n_pauses, self.t_ref_end = 0.0, 1.0, False, 0, None
        self.blocked, self.block_n, self.free_n, self.excess, self.n_blocks = False, 0, 0, 0.0, 0
        g = config.GAINS[config.WHEEL_CTRL]
        self.wheel_gains = dict(g)
        self.ctrls = controller.make(config.WHEEL_CTRL, g["kp"], g["ki"], g["kd"], g["ff"], self.st)
        self.hc = HeadingController(self.hgains.get("kp", 0.0), self.hgains.get("ki", 0.0), self.hgains.get("kd", 0.0))
        self.est = None
        self.t_start = None
        self.prev_enc = None
        self.ideal = [0.0, 0.0, 0.0]          # x, y, theta_ref (integral of the references)
        self.t_end = None
        self.finished = threading.Event()
        self.live = None

    def start(self):
        self.t0 = time.time()
        self.link.subscribe(self.on_sample)
        threading.Thread(target=self._watchdog, daemon=True).start()

    def request_stop(self, why="ABORTADA: STOP pulsado"):
        self.link.stop()
        if self.phase != "done":
            self._finish(why)

    def _watchdog(self):
        while not self.finished.is_set():
            time.sleep(0.05)
            if time.time() - self.link.last_rx > config.TELEMETRY_TIMEOUT_S and time.time() - self.t0 > 1.0:
                self._finish("ABORTADA: sin telemetria")
            elif time.time() - self.t0 > config.MAX_RUN_TIME_S:
                self._finish("ABORTADA: tiempo maximo")

    def dist_w(self, t):
        d = config.DIST
        return d["w"] if self.dist and d["t"] <= t < d["t"] + d["dur"] else 0.0

    def on_sample(self, s):
        if self.phase == "done":
            return
        if self.prev_enc is not None and max(abs(a - b) for a, b in zip(s.enc, self.prev_enc)) > config.MAX_COUNTS_PER_SAMPLE:
            self._finish("ABORTADA: salto de encoder (dato invalido)")
            return
        self.prev_enc = s.enc
        if self.phase == "rest":
            if len(self.rest) % 10 == 0:
                self.link.stop()
            self.rest.append(s)
            if len(self.rest) * config.DT >= self.st["rest_before_s"]:
                why = estimator.gyro_rest_check(self.rest[-50:])
                if why:
                    self._finish("ABORTADA: " + why)
                    return
                self.est = estimator.Estimator(estimator.gyro_bias(self.rest), self.st["k_lin"], self.st["k_rot"],
                                               self.st["heading_source"])
                self.est.step(s)
                self.t_start = s.t_ms
                self.phase = "move"
            return
        e = self.est.step(s)
        dt = e["dt"] if e["dt"] > 0 else config.DT
        t = (s.t_ms - self.t_start) / 1000.0
        rec = self.recover and self.head != "none"
        # 0. blocked detection: PWM much higher than the feedforward model needs for the measured speed
        meas0 = (e["rpm1"], e["rpm2"], e["rpm3"])
        self.excess = sum(abs(s.pwm[i]) - abs(self.ctrls[i].ff(meas0[i])) for i in range(3))
        if self.excess > config.BLOCK_EXCESS_PWM:
            self.block_n, self.free_n = self.block_n + 1, 0
        else:
            self.block_n, self.free_n = 0, self.free_n + 1
        if rec and not self.blocked and self.block_n * config.DT >= config.BLOCK_S:
            self.blocked = True
            self.n_blocks += 1
        elif self.blocked and self.free_n * config.DT >= config.BLOCK_RELEASE_S:
            self.blocked = False
        self.est.freeze_xy = self.blocked
        # 1. reference at the reference time tau. tau advances with the scale (0..1): when the robot is
        #    blocked, pushed or held, the reference pauses (scale -> 0) and resumes where it stopped.
        self.tau += self.scale * dt
        x_i, y_i, th_r = self.ideal
        if self.mode == "omni":
            vx_r, vy_r = (q * self.scale for q in self.ref.at(self.tau))
            v_r, w_r = math.hypot(vx_r, vy_r), 0.0
            self.ideal = [x_i + vx_r * dt, y_i + vy_r * dt, 0.0]
        else:
            v_r, w_r = (q * self.scale for q in self.ref.at(self.tau))
            vx_r, vy_r = v_r * math.cos(th_r + 0.5 * w_r * dt), v_r * math.sin(th_r + 0.5 * w_r * dt)
            self.ideal = [x_i + vx_r * dt, y_i + vy_r * dt, th_r + w_r * dt]
        th_ref = self.ideal[2]
        th = e["th"]
        e_th = wrap(th_ref - th)
        ex, ey = self.ideal[0] - e["x"], self.ideal[1] - e["y"]               # position error, world frame
        e_al = math.cos(th) * ex + math.sin(th) * ey                          # along the robot heading
        e_lat = -math.sin(th) * ex + math.cos(th) * ey                        # to the left of the robot
        # 2. pause / resume (recovery). Differential: lateral error is corrected while moving, so it
        #    does not keep the reference paused; omni corrects the position in any direction.
        e_pos = math.hypot(ex, ey) if self.mode == "omni" else abs(e_al)
        if rec and self.pos_corr is False:
            e_pos = 0.0
        if rec:
            if self.blocked:
                if not self.paused:
                    self.n_pauses += 1
                self.paused = True
            elif not self.paused and (abs(e_th) > config.E_TH_PAUSE or e_pos > config.E_POS_PAUSE):
                self.paused = True
                self.n_pauses += 1
            elif self.paused and abs(e_th) < config.E_TH_RESUME and e_pos < config.E_POS_RESUME:
                self.paused = False
        else:
            self.paused = False
        target = 0.0 if self.paused else 1.0
        self.scale += max(-config.SCALE_RATE * dt, min(config.SCALE_RATE * dt, target - self.scale))
        # 3. heading controller (P / PID): orientation error -> yaw-rate correction
        w_ff = w_r if (self.head_ff or self.head == "none") else 0.0
        if self.head == "none":
            corr = 0.0
            self.hc.terms = (0.0, 0.0, 0.0)
        else:
            corr = self.hc.step(e_th, w_r - e["w"], dt)
        w_d = self.dist_w(t)
        # 4. position correction (optional) and kinematics -> wheel references
        lk, lr = self.st["k_lin"], self.st["k_rot"]
        v_a, w_a = self.ref.at(self.tau + self.st["ff_lookahead"])           # feedforward look-ahead
        w_lat = 0.0
        if self.mode == "omni":
            cx = cy = 0.0
            if self.pos_corr and self.head != "none":
                cx, cy = config.K_POS_OMNI * ex, config.K_POS_OMNI * ey
                n = math.hypot(cx, cy)
                if n > config.POS_CORR_MAX:
                    cx, cy = cx * config.POS_CORR_MAX / n, cy * config.POS_CORR_MAX / n
            def body(vx, vy):
                return vx * math.cos(th) + vy * math.sin(th), -vx * math.sin(th) + vy * math.cos(th)
            v_cmd = math.hypot(vx_r + cx, vy_r + cy)
            w_cmd = corr
            refs = kinematics.wheel_rpm_body(*body(vx_r + cx, vy_r + cy), w_cmd + w_d, lk, lr)
            refs_ff = kinematics.wheel_rpm_body(*body(v_a * self.scale + cx, w_a * self.scale + cy), w_cmd + w_d, lk, lr)
        else:
            v_cmd = v_r
            if self.pos_corr and self.head != "none":
                # Kanayama tracking terms: v = v_r cos(e_th) + K_ALONG e_al ; w += v_r K_LAT e_lat
                dv = max(-config.POS_CORR_MAX, min(config.POS_CORR_MAX, config.K_ALONG * e_al))
                v_cmd = v_r * math.cos(e_th) + dv
                w_lat = max(-config.W_LAT_MAX, min(config.W_LAT_MAX, v_r * config.K_LAT * e_lat))
            w_cmd = w_ff + corr + w_lat
            refs = kinematics.wheel_rpm(v_cmd, w_cmd + w_d, lk, lr)
            w_a = (w_a * self.scale if (self.head_ff or self.head == "none") else 0.0) + corr + w_lat
            refs_ff = kinematics.wheel_rpm(v_cmd - v_r + v_a * self.scale, w_a + w_d, lk, lr)
        # 5. wheel controllers (Assignment 1)
        meas = (e["rpm1"], e["rpm2"], e["rpm3"])
        if self.tau >= self.ref.T and self.t_ref_end is None:
            self.t_ref_end = t
        settle = config.SETTLE_S if self.head != "none" else 0.0
        active = self.t_ref_end is None or t <= self.t_ref_end + settle
        if active:
            u = [c.step(r, m, dt, rf) for c, r, m, rf in zip(self.ctrls, refs, meas, refs_ff)]
            self.link.raw_pwm(*[int(round(q)) for q in u])
        else:
            u = [0.0, 0.0, 0.0]
            self.link.raw_pwm(0, 0, 0)
        # safety
        for i in range(3):
            p, r = s.pwm[i], meas[i]
            bad = abs(p) > config.REVERSE_PWM and abs(r) > config.REVERSE_RPM and (p > 0) != (r > 0)
            self.rev_n[i] = self.rev_n[i] + 1 if bad else 0
            self.sat_n[i] = self.sat_n[i] + 1 if abs(p) >= config.PWM_MAX - 1 else 0
            if self.rev_n[i] * config.DT >= config.REVERSE_S:
                self._finish(f"ABORTADA: rueda {i + 1} gira contra su PWM (revisar encoder)")
                return
            if self.sat_n[i] * config.DT >= config.SAT_ABORT_S:
                self._finish(f"ABORTADA: rueda {i + 1} saturada mas de {config.SAT_ABORT_S} s")
                return
        hp, hi, hd = self.hc.terms
        row = dict(e, tau=self.tau, scale=self.scale, paused=int(self.paused), blocked=int(self.blocked), excess=self.excess, v_ref=v_r, v_cmd=v_cmd, w_ref=w_r,
                   w_cmd=w_cmd, w_corr=corr, w_lat=w_lat, w_dist=w_d, e_th=e_th, th_ref=th_ref, e_x=ex, e_y=ey,
                   e_al=e_al, e_lat=e_lat, vx_ref=vx_r, vy_ref=vy_r,
                   hp=hp, hi=hi, hd=hd, x_ideal=self.ideal[0], y_ideal=self.ideal[1],
                   ref1=refs[0], ref2=refs[1], ref3=refs[2], u1=u[0], u2=u[1], u3=u[2])
        self.rows.append(row)
        self.live = row
        if not active and self.t_end is None:
            self.t_end = t
        if self.t_end is not None and t > self.t_end + config.REST_AFTER_S:
            self._finish("completada")

    def _finish(self, result):
        if self.phase == "done":
            return
        self.phase = "done"
        self.result = result
        self.link.unsubscribe(self.on_sample)
        self.link.stop()
        try:
            self.save()
        finally:
            self.finished.set()

    def save(self):
        os.makedirs(self.dir, exist_ok=True)
        with open(os.path.join(self.dir, "data.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=COLS, extrasaction="ignore")
            w.writeheader()
            for r in self.rows:
                w.writerow({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
        self.summary = _finite(dict(summarize(self.rows, self.ref), run_id=self.run_id, kind=self.kind,
                                    params=self.params, head=self.head, head_gains=self.hgains, head_ff=self.head_ff,
                                    dist=self.dist, mode=self.mode, recover=self.recover, pos_corr=self.pos_corr,
                                    n_pauses=self.n_pauses, n_blocks=self.n_blocks, gyro_bias_dps=self.est.bias if self.est else None,
                                    gyro_rejected=self.est.gyro_rejected if self.est else None, wheel_ctrl=config.WHEEL_CTRL, wheel_gains=self.wheel_gains,
                                    label=self.label, settings=self.st, result=self.result,
                                    real=not getattr(self.link, "virtual", False),
                                    date=time.strftime("%Y-%m-%dT%H:%M:%S")))
        save_json(os.path.join(self.dir, "summary.json"), self.summary)
        if self.rows:
            import plots
            plots.plot_run(self.rows, self.summary, self.dir)


def summarize(rows, ref):
    if not rows:
        return {}
    c = {k: np.array([r[k] for r in rows], dtype=float) for k in rows[0] if isinstance(rows[0][k], (int, float))}
    mov = c["tau"] < ref.T
    out = {"duration_s": float(c["t"][-1]), "paused_s": float(np.sum(c["paused"]) * config.DT)}
    for i in (1, 2, 3):
        e = (c[f"ref{i}"] - c[f"rpm{i}"])[mov]
        out[f"wheel{i}_err_rms_rpm"] = float(np.sqrt(np.mean(e ** 2)))
    sat = np.abs(np.stack([c["pwm1"], c["pwm2"], c["pwm3"]])) >= config.PWM_MAX - 1
    out["pwm_saturated_pct"] = float(100 * sat[:, mov].any(axis=0).mean())
    eth = np.degrees(c["e_th"])
    out["e_th_rms_deg"] = float(np.sqrt(np.mean(eth[mov] ** 2)))
    out["e_th_max_deg"] = float(np.max(np.abs(eth[mov])))
    out["e_th_final_deg"] = float(eth[-1])
    # heading error after the trajectory (gyroscope = best real reference, compared with theta_ref)
    out["e_th_gyro_final_deg"] = float(math.degrees(wrap(c["th_ref"][-1] - c["th_gyro"][-1])))
    out["v_err_rms"] = float(np.sqrt(np.mean((c["v_ref"] - c["v"])[mov] ** 2)))
    out["w_err_rms"] = float(np.sqrt(np.mean((c["w_cmd"] - c["w"])[mov] ** 2)))
    P = np.stack([c["x_ideal"], c["y_ideal"]], 1)
    Q = np.stack([c["x"], c["y"]], 1)
    d = np.array([np.min(np.hypot(*(P - q).T)) for q in Q[::5]])
    out["path_dev_rms_m"] = float(np.sqrt(np.mean(d ** 2)))
    out["path_dev_max_m"] = float(d.max())
    out["final_x"], out["final_y"] = float(c["x"][-1]), float(c["y"][-1])
    out["final_x_ideal"], out["final_y_ideal"] = float(c["x_ideal"][-1]), float(c["y_ideal"][-1])
    out["final_pos_err_m"] = float(math.hypot(c["x"][-1] - c["x_ideal"][-1], c["y"][-1] - c["y_ideal"][-1]))
    out["final_th_deg"] = float(math.degrees(c["th"][-1]))
    out["final_th_ref_deg"] = float(math.degrees(c["th_ref"][-1]))
    out["final_th_enc_deg"] = float(math.degrees(c["th_enc"][-1]))
    out["final_th_gyro_deg"] = float(math.degrees(c["th_gyro"][-1]))
    out["final_th_bno_deg"] = float(math.degrees(c["th_bno"][-1]))
    out["distance_m"] = float(np.sum(np.hypot(np.diff(c["x"]), np.diff(c["y"]))))
    return out


class FloorCalibration:
    """Feedforward calibration ON THE FLOOR (from U3): the robot rotates in place holding 80 and
    160 RPM per wheel, CCW and CW. The mean PWM gives PWM = offset + RPM / K per wheel."""

    def __init__(self, link):
        self.link = link
        self.phase, self.result = "rest", ""
        self.st = settings.load()
        self.ctrls = controller.make("PID", 0.3, 4.0, 0.0, True, self.st)
        self.levels = [(r, d) for r in config.CAL_RPM for d in (1, -1)]
        self.k, self.t_level, self.n = 0, None, 0
        self.acc = {lv: [] for lv in self.levels}
        self.est = estimator.Estimator()
        self.finished = threading.Event()
        self.points, self.fit = [], None
        self.rows, self.run_id = [], "calibration"

    def start(self):
        self.t0 = time.time()
        self.link.subscribe(self.on_sample)

    def request_stop(self, why="ABORTADA: STOP pulsado"):
        self.link.stop()
        self._finish(why)

    def on_sample(self, s):
        if self.phase == "done":
            return
        e = self.est.step(s)
        self.n += 1
        if time.time() - self.link.last_rx > config.TELEMETRY_TIMEOUT_S or time.time() - self.t0 > 30:
            self._finish("ABORTADA: telemetria o tiempo")
            return
        if self.n < 25:
            self.link.raw_pwm(0, 0, 0)
            return
        self.phase = "calibrando"
        if self.t_level is None:
            self.t_level = s.t_ms
        rpm, d = self.levels[self.k]
        t = (s.t_ms - self.t_level) / 1000.0
        meas = (e["rpm1"], e["rpm2"], e["rpm3"])
        u = [c.step(rpm * d, m, config.DT) for c, m in zip(self.ctrls, meas)]
        self.link.raw_pwm(*[int(round(x)) for x in u])
        if t > config.CAL_HOLD_S / 2:
            self.acc[(rpm, d)].append((meas, s.pwm))
        if t > config.CAL_HOLD_S:
            self.k += 1
            self.t_level = s.t_ms
            for c in self.ctrls:
                c.reset()
            if self.k >= len(self.levels):
                self._compute()
                self._finish("completada")

    def _compute(self):
        fit = {"offset": [], "k": []}
        for i in range(3):
            pts = []
            for rpm in config.CAL_RPM:
                r = [abs(m[i]) for lv in ((rpm, 1), (rpm, -1)) for m, _ in self.acc[lv]]
                p = [abs(q[i]) for lv in ((rpm, 1), (rpm, -1)) for _, q in self.acc[lv]]
                pts.append((float(np.mean(r)), float(np.mean(p))))
            (r1, p1), (r2, p2) = pts
            k = (r2 - r1) / (p2 - p1) if p2 > p1 else config.MOTOR_K_RPM_PER_PWM
            fit["k"].append(round(k, 3))
            fit["offset"].append(round(max(0.0, p1 - r1 / k), 1))
            self.points.append({"wheel": i + 1, "points_rpm_pwm": pts})
        self.fit = fit
        settings.save({"ff_offset": fit["offset"], "ff_k": fit["k"]})
        log_file = os.path.join(BASE, ("demo_" if getattr(self.link, "virtual", False) else "") + "calibration_log.json")
        log = load_json(log_file) or []
        log.append({"date": time.strftime("%Y-%m-%dT%H:%M:%S"), "points": self.points, "fit": fit,
                    "real": not getattr(self.link, "virtual", False)})
        save_json(log_file, log)

    def _finish(self, result):
        if self.phase == "done":
            return
        self.phase, self.result = "done", result
        self.link.unsubscribe(self.on_sample)
        self.link.stop()
        self.finished.set()
