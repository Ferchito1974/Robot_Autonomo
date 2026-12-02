"""plots.py - Figures of one experiment (saved next to data.csv)."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

WCOL = ["#7c3aed", "#dc2626", "#2563eb"]
WNAME = ["Wheel 1 (rear)", "Wheel 2 (right)", "Wheel 3 (left)"]
HNAME = {"none": "no heading control", "P": "P heading control", "PID": "PID heading control"}


def col(rows, k):
    return np.array([r[k] if r.get(k) is not None else np.nan for r in rows], dtype=float)


def _save(fig, p):
    fig.tight_layout()
    fig.savefig(p, dpi=130)
    plt.close(fig)


def _shade(ax, t, rows):
    """Orange: perturbation applied; grey: reference paused (recovery); red: robot blocked."""
    for k, c, n in (("w_dist", "#f59e0b", "disturbance applied"), ("paused", "0.6", "reference paused (recovery)"),
                    ("blocked", "#dc2626", "robot blocked (held / obstacle)")):
        if k in rows[0]:
            on = np.abs(col(rows, k)) > 0
            if on.any():
                ax.fill_between(t, 0, 1, where=on, color=c, alpha=.18, transform=ax.get_xaxis_transform(), label=n)


def plot_run(rows, s, d):
    t = col(rows, "t")
    lab = s.get("label", "")
    if s.get("mode") == "omni":
        lab = "omni " + lab
    # 1. orientation and orientation error
    fig, axs = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True)
    axs[0].plot(t, np.degrees(col(rows, "th_ref")), "k--", lw=1.3, label="θ desired (reference)")
    axs[0].plot(t, np.degrees(col(rows, "th")), color="#16a34a", lw=2, label="θ estimated (Kalman gyro + encoders)")
    axs[0].plot(t, np.degrees(col(rows, "th_enc")), color="#2563eb", lw=1, alpha=.7, label="θ encoders only")
    axs[0].plot(t, np.degrees(col(rows, "th_bno")), color="#f59e0b", lw=1, alpha=.8, ls=":", label="θ BNO085 yaw")
    axs[0].set_ylabel("Orientation θ [deg]")
    axs[1].plot(t, np.degrees(col(rows, "e_th")), color="#dc2626", lw=1.6, label="e_θ = θ_ref − θ")
    _shade(axs[1], t, rows)
    axs[1].axhline(0, color="0.4", lw=.8)
    axs[1].set_ylabel("Orientation error [deg]"); axs[1].set_xlabel("Time [s]")
    for a in axs:
        a.grid(alpha=.3); a.legend(fontsize=8, loc="best")
    axs[0].set_title(f"Orientation: {lab}")
    _save(fig, os.path.join(d, "orientation.png"))
    # 2. wheels
    fig, axs = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    for i in range(3):
        axs[i].plot(t, col(rows, f"ref{i + 1}"), "k--", lw=1.1, label="reference")
        axs[i].plot(t, col(rows, f"rpm{i + 1}"), color=WCOL[i], lw=1.5, label="measured (Kalman)")
        axs[i].set_ylabel(f"{WNAME[i]}\n[RPM]", fontsize=9); axs[i].grid(alpha=.3); axs[i].legend(fontsize=8, loc="upper right")
        axs[3].plot(t, col(rows, f"pwm{i + 1}"), color=WCOL[i], lw=1.2, label=f"PWM {i + 1}")
    axs[3].axhline(255, color="0.5", ls=":"); axs[3].axhline(-255, color="0.5", ls=":")
    axs[3].set_ylabel("PWM"); axs[3].set_xlabel("Time [s]"); axs[3].grid(alpha=.3); axs[3].legend(fontsize=8, ncol=3)
    axs[0].set_title(f"Wheel speeds, reference vs measured: {lab}")
    _save(fig, os.path.join(d, "wheels.png"))
    # 3. robot velocities
    fig, axs = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True)
    if s.get("mode") == "omni":
        x, y = col(rows, "x"), col(rows, "y")
        axs[0].plot(t, col(rows, "vx_ref"), "k--", lw=1.1, label="Vx reference (world)")
        axs[0].plot(t, col(rows, "vy_ref"), "k:", lw=1.1, label="Vy reference (world)")
        axs[0].plot(t, np.gradient(x, t), color="#16a34a", lw=1.4, label="Vx measured (odometry)")
        axs[0].plot(t, np.gradient(y, t), color="#2563eb", lw=1.4, label="Vy measured (odometry)")
    else:
        axs[0].plot(t, col(rows, "v_ref"), "k--", lw=1.1, label="v reference")
        if "v_cmd" in rows[0]:
            axs[0].plot(t, col(rows, "v_cmd"), color="#7c3aed", lw=1.1, label="v command (with position correction)")
        axs[0].plot(t, col(rows, "v"), color="#16a34a", lw=1.5, label="v measured (encoders)")
    _shade(axs[0], t, rows)
    axs[0].set_ylabel("Linear velocity [m/s]")
    axs[1].plot(t, col(rows, "w_ref"), "k--", lw=1.1, label="ω trajectory")
    axs[1].plot(t, col(rows, "w_cmd"), color="#7c3aed", lw=1.3, label="ω_ref = ω trajectory + controller")
    axs[1].plot(t, col(rows, "w"), color="#16a34a", lw=1.4, label="ω measured (Kalman)")
    axs[1].set_ylabel("Angular velocity [rad/s]"); axs[1].set_xlabel("Time [s]")
    for a in axs:
        a.grid(alpha=.3); a.legend(fontsize=8, loc="upper right")
    axs[0].set_title(f"Robot linear and angular velocity: {lab}")
    _save(fig, os.path.join(d, "velocity.png"))
    # 4. trajectory
    fig, ax = plt.subplots(figsize=(6.2, 6.2))
    ax.plot(col(rows, "x_ideal"), col(rows, "y_ideal"), "k--", lw=1.2, label="desired path")
    ax.plot(col(rows, "x"), col(rows, "y"), color="#16a34a", lw=2, label="odometry")
    ax.plot(0, 0, "ko", ms=5)
    ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlabel("X [m] (initial forward direction)"); ax.set_ylabel("Y [m]")
    ax.set_title(f"Estimated trajectory: {lab}")
    _save(fig, os.path.join(d, "xy.png"))
