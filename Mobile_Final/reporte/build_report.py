#!/usr/bin/env python3
"""
build_report.py - Technical report (PDF) of AMR Final Test Unit 3: orientation control and trajectory
tracking with the 3-wheel FutBot Omni driven as a differential robot (plus an omnidirectional mode).
Same format as the AMR Assessment 1 Unit 3 report (cover page with logo, serif text, grid tables).

All numbers in the tables and figures are computed from the saved runs (../runs).

Usage (from Mobile_Final/):
    ../tarea_odometria/venv/bin/python reporte/build_report.py
Output: reporte/AMR_FT_U3_Fernando_Euan.pdf
"""
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
RUNS = os.path.join(PROJ, "runs")
sys.path.insert(0, PROJ)

import matplotlib                                                    # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                      # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

import config                                                        # noqa: E402

from reportlab.lib import colors                                     # noqa: E402
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY                # noqa: E402
from reportlab.lib.pagesizes import letter                           # noqa: E402
from reportlab.lib.styles import ParagraphStyle                      # noqa: E402
from reportlab.lib.units import cm                                   # noqa: E402
from reportlab.lib.utils import ImageReader                          # noqa: E402
from reportlab.pdfbase import pdfmetrics                             # noqa: E402
from reportlab.pdfbase.pdfmetrics import registerFontFamily          # noqa: E402
from reportlab.pdfbase.ttfonts import TTFont                         # noqa: E402
from reportlab.platypus import (CondPageBreak, Image, KeepTogether, PageBreak, Paragraph,  # noqa: E402
                                SimpleDocTemplate, Spacer, Table, TableStyle)

# ── cover data ───────────────────────────────────────────────────────────
TITLE = "Orientation Control and Trajectory Tracking for a Mobile Robot"
COURSE = "Advanced Mobile Robotics"
GROUP = "Group 9A"
PROFESSOR = "Professor: Adrián Puerto"
AUTHORS = ["Enrique de Jesus Narvaez Varguez", "Fernando Patricio Euan Maas", "Paola Sofia Rivera Medina",
           "Rennata Gonzalez Ruiz", "Salvador Camarillo Rivera", "Samuel Diaz Ríos"]
DATE = "December 2, 2026"
FIG = os.path.join(HERE, "fig")
OUT = os.path.join(HERE, "AMR_FT_U3_Fernando_Euan.pdf")
LOGO = os.path.join(HERE, "logo_upy.png")
os.makedirs(FIG, exist_ok=True)

FD = "/usr/share/fonts/truetype/liberation2/"
for n, f in (("TR", "LiberationSerif-Regular.ttf"), ("TR-B", "LiberationSerif-Bold.ttf"),
             ("TR-I", "LiberationSerif-Italic.ttf"), ("TR-BI", "LiberationSerif-BoldItalic.ttf"),
             ("MONO", "LiberationMono-Regular.ttf")):
    pdfmetrics.registerFont(TTFont(n, FD + f))
registerFontFamily("TR", normal="TR", bold="TR-B", italic="TR-I", boldItalic="TR-BI")
plt.rcParams.update({"font.family": "serif", "font.serif": ["Liberation Serif", "DejaVu Serif"],
                     "mathtext.fontset": "stix", "axes.titlesize": 11, "axes.labelsize": 10})

WCOL = ["#7c3aed", "#dc2626", "#2563eb"]
WNAME = ["Wheel 1 (rear)", "Wheel 2 (right)", "Wheel 3 (left)"]
HCOL = {"none": "#6b7280", "P": "#16a34a", "PID": "#2563eb"}
HLAB = {"none": "no heading control", "P": "P", "PID": "PID"}


# ── data ─────────────────────────────────────────────────────────────────
def load_json(p):
    with open(p) as f:
        return json.load(f)


_cache = {}


def run(rid):
    """(summary, columns as numpy arrays) of a saved run."""
    if rid in _cache:
        return _cache[rid]
    d = os.path.join(RUNS, rid)
    s = load_json(os.path.join(d, "summary.json"))
    with open(os.path.join(d, "data.csv")) as f:
        rows = list(csv.DictReader(f))
    c = {}
    for k in rows[0]:
        try:
            c[k] = np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in rows])
        except ValueError:
            pass
    _cache[rid] = (s, c)
    return s, c


# runs used in the report (all real, on the floor, 02-dic-2026)
R_CMP = {   # 0.3 m/s, differential, heading control only (before the recovery functions were added)
    "line":   {"none": "line_none_20261202_031441", "P": "line_P_20261202_031459"},
    "circle": {"none": "circle_none_20261202_031223", "P": "circle_P_20261202_031202", "PID": "circle_PID_20261202_031238"},
    "square": {"none": "square_none_20261202_031253", "P": "square_P_20261202_032039", "PID": "square_PID_20261202_031339"},
}
R_DIST = {"none": "line_none_dist_20261202_031517", "P": "line_P_dist_20261202_031535", "PID": "line_PID_dist_20261202_031554"}
R_SPEED = [("circle", "P", "circle_P_20261202_032013"), ("circle", "P", "circle_P_20261202_032026"),
           ("square", "P", "square_P_20261202_032039"), ("circle", "PID", "circle_PID_20261202_032120"),
           ("circle", "PID", "circle_PID_20261202_032141"), ("square", "PID", "square_PID_20261202_032229"),
           ("line", "PID", "line_PID_20261202_032206"),
           ("circle", "P", "circle_P_20261202_033211"), ("square", "P", "square_P_20261202_033225")]
R_OMNI = ["circle_omni_P_20261202_033145", "square_omni_P_20261202_033157", "circle_omni_PID_20261202_033306",
          "circle_omni_PID_20261202_033322", "square_omni_PID_20261202_033332"]
R_PUSH = ["square_P_20261202_033455", "square_P_20261202_033522", "circle_P_20261202_033545",
          "circle_PID_20261202_033605"]
R_REC = ["square_PID_20261202_033618", "square_omni_P_20261202_033417", "square_omni_P_20261202_033440"]
R_HELD_OLD = "circle_P_20261202_031734"        # held by hand before the recovery existed (no feedforward)
R_EST = "square_P_20261202_032039"
R_DRIFT = "square_P_20261202_031316"            # gyroscope bias changed during the run (BNO yaw and encoders agree)


# ── figures ──────────────────────────────────────────────────────────────
def save(fig, name):
    p = os.path.join(FIG, name)
    fig.tight_layout()
    fig.savefig(p, dpi=170)
    plt.close(fig)
    return p


def shade(ax, c):
    for k, col, n in (("w_dist", "#f59e0b", "disturbance"), ("paused", "0.55", "reference paused"),
                      ("blocked", "#dc2626", "robot blocked")):
        if k in c and np.nanmax(np.abs(c[k])) > 0:
            ax.fill_between(c["t"], 0, 1, where=np.abs(c[k]) > 0, color=col, alpha=.18,
                            transform=ax.get_xaxis_transform(), label=n)


def fig_architecture():
    fig, ax = plt.subplots(figsize=(10.5, 3.3))
    ax.set_xlim(0, 10.5); ax.set_ylim(0, 3.3); ax.axis("off")
    boxes = [(0.05, "Trajectory", "line / circle / square\nv(t), ω(t), S-curve\nθ_ref = ∫ω dt", "#e0f2fe"),
             (2.15, "Heading controller", "e_θ = wrap(θ_ref − θ)\nP or PID → ω_ref\n(+ ω of the trajectory)", "#dcfce7"),
             (4.25, "Kinematics", "(v, ω_ref) → RPM\nof the 3 wheels\n(differential use)", "#dcfce7"),
             (6.35, "Wheel PID ×3", "Assignment 1:\nfeedforward + PID\n50 Hz, Python", "#fef3c7"),
             (8.45, "Robot", "Arduino Mega: PWM\nencoders, BNO085\n(FutBot_fw_v5)", "#fee2e2")]
    for x, t, s, c in boxes:
        ax.add_patch(FancyBboxPatch((x, 1.25), 1.85, 1.6, boxstyle="round,pad=0.04", fc=c, ec="0.3"))
        ax.text(x + 0.925, 2.72, t, ha="center", va="top", fontsize=10.5, weight="bold")
        ax.text(x + 0.925, 2.27, s, ha="center", va="top", fontsize=8.8)
    for x in (1.9, 4.0, 6.1, 8.2):
        ax.add_patch(FancyArrowPatch((x, 2.05), (x + 0.25, 2.05), arrowstyle="-|>", mutation_scale=12))
    ax.add_patch(FancyBboxPatch((3.2, 0.15), 3.9, 0.7, boxstyle="round,pad=0.04", fc="#f3f4f6", ec="0.3"))
    ax.text(5.15, 0.5, "Estimation: Kalman per wheel (encoders); heading Kalman\n(gyroscope + encoders); odometry x, y",
            ha="center", va="center", fontsize=8.6)
    ax.add_patch(FancyArrowPatch((9.4, 1.25), (7.15, 0.5), connectionstyle="arc3,rad=-0.2", arrowstyle="-|>",
                                 mutation_scale=12, color="#6b7280"))
    ax.add_patch(FancyArrowPatch((3.2, 0.5), (3.05, 1.25), connectionstyle="arc3,rad=-0.3", arrowstyle="-|>",
                                 mutation_scale=12, color="#6b7280"))
    ax.text(2.0, 0.55, "θ, ω", fontsize=9, color="#374151")
    ax.add_patch(FancyArrowPatch((7.1, 0.75), (7.25, 1.25), arrowstyle="-|>", mutation_scale=10, color="#6b7280"))
    ax.text(7.35, 0.9, "wheel RPM", fontsize=8.5, color="#374151")
    return save(fig, "architecture.png")


def fig_geometry():
    fig, ax = plt.subplots(figsize=(5.4, 5.4))
    ax.add_patch(Circle((0, 0), 1.25, fc="#f3f4f6", ec="0.4"))
    for i, a_deg in enumerate(config.WHEEL_ANGLES_DEG):
        a = math.radians(a_deg)
        px, py = math.cos(a), math.sin(a)
        ax.add_patch(Rectangle((px - 0.32, py - 0.1), 0.64, 0.2, fc="0.25",
                               transform=matplotlib.transforms.Affine2D().rotate_deg_around(px, py, a_deg + 90)
                               + ax.transData))
        d = (-math.sin(a), math.cos(a))
        ax.add_patch(FancyArrowPatch((px, py), (px + 0.5 * d[0], py + 0.5 * d[1]), arrowstyle="-|>",
                                     mutation_scale=13, color=WCOL[i], lw=1.8))
        ax.text(1.72 * px, 1.72 * py, f"Wheel {i + 1}\n{a_deg:.0f}°", ha="center", va="center", fontsize=9.5,
                color=WCOL[i])
        ax.plot([0, px], [0, py], color="0.6", ls=":", lw=1)
    ax.add_patch(FancyArrowPatch((0, 0), (0, 0.75), arrowstyle="-|>", mutation_scale=14, color="#16a34a", lw=2))
    ax.text(0.06, 0.5, "v (front)", color="#16a34a", fontsize=9)
    ax.annotate("", xy=(-0.35, 0.25), xytext=(0.35, 0.25),
                arrowprops=dict(arrowstyle="-|>", connectionstyle="arc3,rad=0.6", color="#f59e0b", lw=1.6))
    ax.text(-0.15, -0.05, "ω", color="#f59e0b", fontsize=11)
    ax.text(-0.7, -0.4, "L = 95 mm", fontsize=8.5, color="0.35")
    ax.text(-2.05, -2.05, "Colored arrows: positive direction of each wheel (CCW)", fontsize=8, color="0.3")
    ax.set_xlim(-2.1, 2.1); ax.set_ylim(-2.2, 2.1); ax.set_aspect("equal"); ax.axis("off")
    return save(fig, "geometry.png")


def fig_experiment(rid, name):
    """Recorded variables of one run: orientation, error, wheels 2/3 (and 1), v and ω, XY."""
    s, c = run(rid)
    t = c["t"]
    fig = plt.figure(figsize=(11, 9.6))
    gs = fig.add_gridspec(4, 2, width_ratios=[1.4, 1])
    a = fig.add_subplot(gs[0, 0])
    a.plot(t, np.degrees(c["th_ref"]), "k--", lw=1.2, label="θ desired")
    a.plot(t, np.degrees(c["th"]), color="#16a34a", lw=1.8, label="θ estimated")
    a.set_ylabel("θ [deg]"); a.legend(fontsize=8, loc="upper left"); a.grid(alpha=.3)
    a.set_title("Desired and estimated orientation")
    a = fig.add_subplot(gs[1, 0])
    a.plot(t, np.degrees(c["e_th"]), color="#dc2626", lw=1.4)
    a.axhline(0, color="0.4", lw=.8); a.set_ylabel("e_θ [deg]"); a.grid(alpha=.3)
    a.set_title("Orientation error")
    a = fig.add_subplot(gs[2, 0])
    for i in (2, 3, 1):
        a.plot(t, c[f"ref{i}"], "--", color=WCOL[i - 1], lw=1, alpha=.8)
        a.plot(t, c[f"rpm{i}"], color=WCOL[i - 1], lw=1.4, label=WNAME[i - 1])
    a.set_ylabel("Wheel speed [RPM]"); a.grid(alpha=.3); a.legend(fontsize=7.5, ncol=3, loc="lower right")
    a.set_title("Wheel speeds: reference (dashed) and measured")
    a = fig.add_subplot(gs[3, 0])
    a.plot(t, c["v_ref"], "k--", lw=1)
    a.plot(t, c["v"], color="#16a34a", lw=1.4, label="v [m/s]")
    a.plot(t, c["w_cmd"], ":", color="#2563eb", lw=1.2)
    a.plot(t, c["w"], color="#2563eb", lw=1.4, label="ω [rad/s]")
    a.set_xlabel("Time [s]"); a.grid(alpha=.3); a.legend(fontsize=8, loc="upper right")
    a.set_title("Linear and angular velocity (dashed/dotted: references)")
    a = fig.add_subplot(gs[0:3, 1])
    a.plot(c["x_ideal"], c["y_ideal"], "k--", lw=1.2, label="desired path")
    a.plot(c["x"], c["y"], color="#16a34a", lw=2, label="odometry")
    a.plot(0, 0, "ko", ms=4)
    if name == "line":
        a.set_ylim(-0.3, 0.3); a.set_xlim(-0.05, 1.1)
    else:
        a.set_aspect("equal")
    a.grid(alpha=.3); a.legend(fontsize=8); a.set_title("Estimated trajectory (X, Y)")
    a.set_xlabel("X [m]"); a.set_ylabel("Y [m]")
    return save(fig, f"exp_{name}.png")


def fig_compare():
    fig, axs = plt.subplots(2, 2, figsize=(11, 8))
    for j, kind in enumerate(("circle", "square")):
        for h, rid in R_CMP[kind].items():
            s, c = run(rid)
            axs[0, j].plot(c["x"], c["y"], color=HCOL[h], lw=1.6, label=HLAB[h])
            axs[1, j].plot(c["t"], np.degrees(c["e_th"]), color=HCOL[h], lw=1.3, label=HLAB[h])
        axs[0, j].plot(c["x_ideal"], c["y_ideal"], "k--", lw=1, label="desired")
        axs[0, j].set_aspect("equal"); axs[0, j].set_title(f"{kind.capitalize()}: odometry")
        axs[0, j].set_xlabel("X [m]"); axs[0, j].set_ylabel("Y [m]")
        axs[1, j].set_title(f"{kind.capitalize()}: orientation error"); axs[1, j].set_xlabel("Time [s]")
        axs[1, j].set_ylabel("e_θ [deg]")
        for a in axs[:, j]:
            a.grid(alpha=.3); a.legend(fontsize=8)
    return save(fig, "compare.png")


def fig_dist():
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.9))
    for h, rid in R_DIST.items():
        s, c = run(rid)
        axs[0].plot(c["t"], np.degrees(c["th"]), color=HCOL[h], lw=1.5, label=HLAB[h])
        axs[1].plot(c["x"], c["y"], color=HCOL[h], lw=1.6, label=HLAB[h])
    shade(axs[0], c)
    axs[1].plot(c["x_ideal"], c["y_ideal"], "k--", lw=1, label="desired")
    axs[0].set_xlabel("Time [s]"); axs[0].set_ylabel("θ [deg] (reference 0)")
    axs[0].set_title("Orientation after a 0.3 s yaw disturbance")
    axs[1].set_aspect("equal"); axs[1].set_xlabel("X [m]"); axs[1].set_ylabel("Y [m]")
    axs[1].set_title("Odometry")
    for a in axs:
        a.grid(alpha=.3); a.legend(fontsize=8)
    return save(fig, "disturbance.png")


def fig_estimation():
    s, c = run(R_EST)
    fig, ax = plt.subplots(figsize=(10, 3.8))
    ax.plot(c["t"], np.degrees(c["th_ref"]), "k--", lw=1.2, label="θ desired")
    ax.plot(c["t"], np.degrees(c["th"]), color="#16a34a", lw=2, label="θ Kalman (gyroscope + encoders)")
    ax.plot(c["t"], np.degrees(c["th_enc"]), color="#2563eb", lw=1.2, label="θ encoders only")
    ax.plot(c["t"], np.degrees(c["th_bno"]), ":", color="#f59e0b", lw=1.4, label="θ BNO085 yaw (not used)")
    ax.set_xlabel("Time [s]"); ax.set_ylabel("θ [deg]"); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_title("Heading estimate on the square (P, 0.6 m/s)")
    return save(fig, "estimation.png")


def fig_omni():
    fig, axs = plt.subplots(1, 3, figsize=(11.5, 3.9))
    for a, rid in zip(axs[:2], (R_OMNI[1], R_OMNI[0])):
        s, c = run(rid)
        a.plot(c["x_ideal"], c["y_ideal"], "k--", lw=1.1, label="desired")
        a.plot(c["x"], c["y"], color="#16a34a", lw=2, label="odometry")
        a.set_aspect("equal"); a.grid(alpha=.3); a.legend(fontsize=8)
        a.set_title(f"Omni {s['kind']} ({s['params']['v']} m/s, {s['head']})")
        a.set_xlabel("X [m]"); a.set_ylabel("Y [m]")
        axs[2].plot(c["t"], np.degrees(c["th"]), lw=1.4, label=f"omni {s['kind']}")
    axs[2].axhline(0, color="k", ls="--", lw=1)
    axs[2].set_title("Orientation (reference 0°)"); axs[2].set_xlabel("Time [s]"); axs[2].set_ylabel("θ [deg]")
    axs[2].grid(alpha=.3); axs[2].legend(fontsize=8)
    return save(fig, "omni.png")


def fig_recovery():
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.4), gridspec_kw={"width_ratios": [1.5, 1]})
    for j, rid in enumerate(R_REC[:2]):
        s, c = run(rid)
        a = axs[j, 0]
        a.plot(c["t"], np.degrees(c["e_th"]), color="#dc2626", lw=1.4, label="e_θ")
        a2 = a.twinx()
        a2.plot(c["t"], c["scale"], color="0.3", lw=1, ls="--", label="reference time scale")
        a2.set_ylim(-0.05, 1.6); a2.set_ylabel("time scale (1 = normal)", fontsize=8)
        shade(a, c)
        a.axhline(0, color="0.4", lw=.7)
        a.set_ylabel("e_θ [deg]"); a.grid(alpha=.3); a.legend(fontsize=7.5, loc="lower left")
        a.set_title(f"{'Omni s' if s.get('mode') == 'omni' else 'S'}quare, {s['head']}: robot held, then released")
        if j == 1:
            a.set_xlabel("Time [s]")
        b = axs[j, 1]
        b.plot(c["x_ideal"], c["y_ideal"], "k--", lw=1.1, label="desired")
        b.plot(c["x"], c["y"], color="#16a34a", lw=2, label="odometry")
        bl = c["blocked"] > 0
        b.plot(c["x"][bl], c["y"][bl], ".", color="#dc2626", ms=3, label="blocked")
        b.set_aspect("equal"); b.grid(alpha=.3); b.legend(fontsize=7.5); b.set_xlabel("X [m]"); b.set_ylabel("Y [m]")
    return save(fig, "recovery.png")


def fig_held_old():
    s, c = run(R_HELD_OLD)
    fig, ax = plt.subplots(figsize=(10, 3.4))
    ax.plot(c["t"], np.degrees(c["th_ref"]), "k--", lw=1.1, label="θ desired")
    ax.plot(c["t"], np.degrees(c["th"]), color="#16a34a", lw=1.8, label="θ estimated")
    ax.plot(c["t"], np.degrees(c["th_enc"]), color="#2563eb", lw=1.1, label="θ encoders (wheels spinning)")
    ax.set_xlabel("Time [s]"); ax.set_ylabel("θ [deg]"); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_title("First version, robot held by hand during the circle: the reference kept advancing")
    return save(fig, "held_old.png")


# ── document helpers (same format as the previous reports) ──────────────
BODY = ParagraphStyle("b", fontName="TR", fontSize=11, leading=16.5, alignment=TA_JUSTIFY, spaceAfter=7)
H1 = ParagraphStyle("h1", parent=BODY, fontName="TR-B", fontSize=11.5, spaceBefore=12, spaceAfter=6, alignment=0,
                    keepWithNext=1)
H2 = ParagraphStyle("h2", parent=H1, fontSize=11, spaceBefore=8, spaceAfter=4)
CAP = ParagraphStyle("c", parent=BODY, fontSize=10, leading=13, alignment=TA_CENTER, spaceAfter=10)
CELL = ParagraphStyle("cell", parent=BODY, fontSize=9.5, leading=12, alignment=0, spaceAfter=0)
COVER = ParagraphStyle("cov", parent=BODY, fontSize=13, leading=20, alignment=TA_CENTER, spaceAfter=10)
EQ = ParagraphStyle("eq", parent=BODY, fontName="TR-I", alignment=TA_CENTER, spaceBefore=2, spaceAfter=8)
story, nfig, ntab = [], [0], [0]


def P(t, st=BODY):
    after_h1 = story and isinstance(story[-1], Paragraph) and story[-1].style is H1
    if st in (H1, H2) and not after_h1:
        story.append(CondPageBreak(6 * cm))
    story.append(Paragraph(t, st))


def bullets(items):
    for i in items:
        story.append(Paragraph(i, ParagraphStyle("bl", parent=BODY, leftIndent=20, bulletIndent=6, spaceAfter=4),
                               bulletText="•"))


def figure(path, cap, w=15.5):
    iw, ih = ImageReader(path).getSize()
    nfig[0] += 1
    story.append(KeepTogether([Spacer(1, 4), Image(path, width=w * cm, height=w * cm * ih / iw), Spacer(1, 4),
                               Paragraph(f"Figure {nfig[0]}. {cap}", CAP)]))
    return nfig[0]


def table(data, widths, cap):
    rows = [[Paragraph(str(c), CELL) for c in r] for r in data]
    t = Table(rows, colWidths=[w * cm for w in widths], hAlign="CENTER")
    t.setStyle(TableStyle([("GRID", (0, 0), (-1, -1), 0.6, colors.black),
                           ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e5e7eb")),
                           ("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("TOPPADDING", (0, 0), (-1, -1), 3),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 3)]))
    ntab[0] += 1
    story.append(KeepTogether([Paragraph(f"Table {ntab[0]}. {cap}", CAP), t, Spacer(1, 10)]))
    return ntab[0]


def f(x, d=1, k=1.0):
    return "-" if x is None or (isinstance(x, float) and not math.isfinite(x)) else f"{x * k:.{d}f}"


def S(rid):
    return run(rid)[0]


def th_final_err(s):
    """Final heading error with the gyroscope (the best real reference), degrees."""
    return s["e_th_gyro_final_deg"]


# ── cover ────────────────────────────────────────────────────────────────
story.append(Spacer(1, 1.2 * cm))
iw, ih = ImageReader(LOGO).getSize()
story.append(Image(LOGO, width=6.2 * cm, height=6.2 * cm * ih / iw, hAlign="LEFT"))
story.append(Spacer(1, 2.2 * cm))
for line in ("Universidad Politécnica de Yucatán", COURSE, GROUP, PROFESSOR):
    P(line, COVER)
story.append(Spacer(1, 0.8 * cm))
for a in AUTHORS:
    P(a, ParagraphStyle("au", parent=COVER, spaceAfter=4))
story.append(Spacer(1, 0.8 * cm))
P("AMR Final Test Unit 3: Orientation Control and Trajectory Tracking", COVER)
story.append(Spacer(1, 0.4 * cm))
P(DATE, COVER)
story.append(PageBreak())

# ── body ─────────────────────────────────────────────────────────────────
P(f"Final Test Unit 3: {TITLE}", ParagraphStyle("t", parent=BODY, fontName="TR-B", fontSize=13,
                                                  alignment=TA_CENTER, spaceAfter=6))
P("Advanced Mobile Robotics (AMR), Prof. Adrián Puerto. Three-wheel robot (FutBot Omni) driven as a differential "
  "robot, with an additional omnidirectional mode", ParagraphStyle("st", parent=BODY, alignment=TA_CENTER, spaceAfter=14))

P("1. Objective and scope", H1)
P("The objective is to implement an orientation (heading) control system on top of the wheel speed controllers "
  "of Assignment 1, using the encoders and the IMU to estimate the orientation, and to use it to follow "
  "straight-line, circular and square trajectories correcting the orientation during the motion. A proportional "
  "(P) heading controller was implemented and, as the additional challenge, a PID heading controller; both are "
  "compared with the open-loop execution of Assignment 1 on the physical robot.")
P("The platform is the team's three-wheel robot with omnidirectional wheels. For this test it is driven as a "
  "differential robot: it only moves forward with a linear velocity v and turns with an angular velocity ω, so "
  "its orientation changes along the circle and at the corners of the square, which is what the heading "
  "controller must regulate. The differential kinematic model (v, ω) → wheel speeds is applied to the three "
  "wheels (Section 3.1). Two extensions were added after the first experiments: an omnidirectional mode, in "
  "which the robot translates without turning while the heading controller keeps θ = 0°, and a recovery "
  "function that pauses the trajectory when the robot is blocked or pushed and resumes it afterwards. As in the "
  "previous assignments, the ESP32 is replaced by an Arduino Mega 2560 that only acquires the sensors and drives "
  "the motors; all the calculations, the control and the data recording run in Python on a Raspberry Pi 5.")
P("Before the tests the chassis of the robot was replaced by a new one with better wheel grip. With the new "
  "chassis, motors 1 and 3 were wired with the opposite polarity; this was detected in the first test (each wheel "
  "was pulsed alone and the encoder and gyroscope signs were checked) and corrected in the firmware "
  "configuration. With the new chassis the ratio between the rotation measured by the gyroscope and the one "
  "predicted by the encoders in a rotation in place dropped from 1.09 (previous chassis) to 1.01.")

P("2. System description", H1)
figure(fig_architecture(), "Control architecture. The heading controller is the outer loop; the wheel speed "
       "controllers of Assignment 1 are kept as the inner loop. Everything above the robot block runs in Python "
       "at 50 Hz (one step per telemetry line).", w=16)
table([["Component", "Description"],
       ["Motors", "3 × BEMONOC 25GA370 12 V, 600 RPM, gearbox 1:10, Hall encoder 12 PPR"],
       ["Encoders", "120 counts per wheel revolution"],
       ["Wheels", "Omnidirectional, at 270°, 30° and 150°, L = 95 mm from the center, diameter 38 mm (firmware)"],
       ["Driver", "Adafruit Motor Shield V2, PWM 0 to 255, LiPo 3S (11.1 V)"],
       ["IMU", "BNO085: gyroscope (Z axis) at 50 Hz, fused yaw (rotation vector) logged for comparison"],
       ["Low level", "Arduino Mega 2560, firmware FutBot_fw_v5 (raw PWM command, telemetry every 20 ms)"],
       ["High level", "Raspberry Pi 5, Python 3.11 (numpy, matplotlib, Flask, pyserial); web interface"]],
      [3.0, 13.0], "Hardware of the experimental platform.")
P("The experiments are launched from a web interface (laptop connected to the robot's Wi-Fi hotspot) where the "
  "trajectory, the heading controller (none, P or PID), its gains and the options are selected; the plots are "
  "shown in real time and every run is stored (CSV with all the variables, metrics and figures). "
  "<b>Safety:</b> a run is stopped with the STOP button, if the telemetry is lost for 300 ms, if an encoder jumps, "
  "if a wheel turns against its PWM or stays saturated for 1 s; the firmware stops the motors if no command "
  "arrives for 500 ms. Before every run the robot stays still for 1.5 s to estimate the gyroscope bias; if the "
  "gyroscope is not still (mean above 2 °/s), the run does not start.")

P("3. Mathematical models", H1)
P("3.1 Kinematic model", H2)
figure(fig_geometry(), "Wheel layout and robot frame. The robot moves forward with v and turns with ω (CCW "
       "positive).", w=8.5)
P("For a robot-frame velocity (v<sub>x</sub>, v<sub>y</sub>, ω), the tangential speed of wheel i of the "
  "three-wheel base is v<sub>i</sub> = −sin(a<sub>i</sub>) v<sub>x</sub> + cos(a<sub>i</sub>) v<sub>y</sub> + "
  "L ω, with a = 270°, 30°, 150°. Driving the robot as a differential robot means v<sub>x</sub> = 0 and "
  "v<sub>y</sub> = v, which gives the wheel references")
P("v<sub>1</sub> = L ω,     v<sub>2</sub> = (√3/2) v + L ω,     v<sub>3</sub> = −(√3/2) v + L ω", EQ)
P("This is the differential rule of the assignment, v<sub>R,L</sub> = v ± ω b/2, applied to the two front wheels "
  "(the right wheel 2 and the left wheel 3, mounted at ±60° from the forward direction, so only √3/2 of each "
  "wheel speed moves the robot forward), while the rear wheel 1 only contributes to the rotation. The wheel speed "
  "in RPM is v<sub>i</sub>/r · 60/2π with r = 19 mm. The inverse relation (forward kinematics) gives v and ω "
  "from the three measured wheel speeds and is used for the odometry. Two calibration factors are applied: "
  "k<sub>lin</sub> = 1.06 (real distance / wheel distance, measured with a tape in Assignment 1) and "
  "k<sub>rot</sub> = 1.0 (new chassis). In the omnidirectional mode the world velocity of the trajectory is "
  "rotated to the robot frame with the measured θ and all three terms of the equation are used.")
P("3.2 Orientation estimation", H2)
P("The orientation is estimated with a Kalman filter with state [θ, ω] (constant angular velocity model, "
  f"process noise {config.KF_HEAD_ACC_STD:.0f} rad/s²) that fuses two measurements of the angular velocity: "
  f"the gyroscope (σ = {config.KF_HEAD_GYRO_STD} rad/s, bias removed at rest, sign corrected because the IMU "
  f"is mounted upside down) and the angular velocity of the encoders from the forward kinematics "
  f"(σ = {config.KF_HEAD_ENC_STD} rad/s). The encoder measurement is noisier and, more importantly, it is wrong "
  "when the wheels slip, so the filter gives most of the weight to the gyroscope; θ is the integral of the "
  "fused ω. The wheel speeds come from one Kalman filter per wheel (Assignment 1), and the position (x, y) is "
  "obtained by integrating v along the estimated θ (odometry). The fused yaw of the BNO085 is logged for "
  "comparison only.")
P("3.3 Motor model", H2)
P(f"Each wheel is a first-order system above a small dead zone, K = {config.MOTOR_K_RPM_PER_PWM} RPM/PWM, "
  f"τ = {config.MOTOR_TAU_S * 1000:.0f} ms, with a 40 ms actuation delay (Assignment 1). The feedforward of the "
  "wheel controllers, PWM = offset + RPM/K, was recalibrated on the floor with the new chassis (rotation in "
  "place at 80 and 160 RPM): offsets 9.1, 13.3 and 5.1 PWM and slopes 2.23, 2.43 and 2.20 RPM/PWM for wheels "
  "1, 2 and 3.")

P("4. Orientation controller", H1)
P("4.1 Control law", H2)
P("The desired orientation is the integral of the angular velocity of the trajectory, θ<sub>ref</sub>(t) = "
  "∫ω<sub>traj</sub> dt (0° for the line, a ramp of 360° for the circle, four steps of 90° for the square). "
  "At every step (50 Hz) the orientation error is computed and normalized to [−π, π]:")
P("e<sub>θ</sub> = wrap(θ<sub>ref</sub> − θ),     wrap(a) = ((a + π) mod 2π) − π", EQ)
P("and the angular velocity reference is")
P("ω<sub>ref</sub> = ω<sub>traj</sub> + K<sub>p</sub> e<sub>θ</sub> + K<sub>i</sub> ∫e<sub>θ</sub> dt + "
  "K<sub>d</sub> (ω<sub>traj</sub> − ω)", EQ)
P("The P controller uses only the proportional term (K<sub>i</sub> = K<sub>d</sub> = 0). The trajectory "
  "angular velocity ω<sub>traj</sub> is added as a feedforward (it can be disabled in the interface), so the "
  "controller only has to correct the deviations; without it, a P controller has a constant error "
  "e<sub>θ</sub> = ω<sub>traj</sub>/K<sub>p</sub> along the circle. The derivative uses the measured angular "
  "velocity instead of differentiating the error (no derivative kick, no noise amplification). The correction "
  f"is limited to ±{config.W_CORR_MAX} rad/s and the integral to ±{config.HEAD_I_MAX} rad/s with anti-windup. "
  "ω<sub>ref</sub> is combined with the linear velocity of the trajectory through the kinematic model of "
  "Section 3.1 to obtain the reference of each wheel, and the wheel controllers of Assignment 1 (PID "
  "K<sub>p</sub> 0.3 PWM/RPM, K<sub>i</sub> 4 PWM/(RPM·s), with feedforward, anti-windup and start-up kick) "
  "are kept unchanged as the inner loop.")
P("4.2 Parameter selection", H2)
P("The gains were selected on a virtual robot that reproduces the motor model, the 40 ms delay and the wheel "
  "loops, by applying a 0.3 s yaw disturbance during a straight line and comparing the response, and then "
  "verified on the real robot. With K<sub>p</sub> = 1 the error was still above 2° at the end of the 5.6 s run; "
  "with K<sub>p</sub> = 3 it was below 2° 0.7 s after the end of the disturbance with one small overshoot, and "
  "K<sub>p</sub> = 4 was only slightly faster but oscillated (two zero crossings). For the "
  "PID, K<sub>i</sub> = 2 s<sup>−2</sup> removes the remaining error and recovers part of the lateral offset "
  "caused by the disturbance, and K<sub>d</sub> = 0.2 lowers the peak error.")
table([["Controller", "K<sub>p</sub> [1/s]", "K<sub>i</sub> [1/s²]", "K<sub>d</sub> [-]", "Feedforward ω<sub>traj</sub>"],
       ["None (Assignment 1)", "0", "0", "0", "yes (open loop)"],
       ["P", f"{config.HEAD_GAINS['P']['kp']}", "0", "0", "yes"],
       ["PID (additional challenge)", f"{config.HEAD_GAINS['PID']['kp']}", f"{config.HEAD_GAINS['PID']['ki']}",
        f"{config.HEAD_GAINS['PID']['kd']}", "yes"]],
      [5.0, 2.4, 2.4, 2.2, 4.0], "Heading controller gains used in all the experiments.")
P("4.3 Recovery and position correction", H2)
P("In the first experiments the robot was held by hand during a circle (Figure "
  f"{nfig[0] + 1}). The time-based reference kept advancing, the error grew beyond 180° and, because the error is "
  "normalized to [−π, π], the controller turned the robot back the other way once released. To make the robot "
  "correct itself after a collision or after being stopped, the reference time τ advances with a scale "
  "s ∈ [0, 1] (dτ = s dt) that is reduced to 0 in 0.5 s when:")
bullets([f"|e<sub>θ</sub>| > {math.degrees(config.E_TH_PAUSE):.0f}° or the position error is larger than "
         f"{config.E_POS_PAUSE * 100:.0f} cm (the reference resumes below {math.degrees(config.E_TH_RESUME):.0f}° and "
         f"{config.E_POS_RESUME * 100:.0f} cm), or",
         "the robot is blocked: the sum over the three wheels of the PWM applied minus the PWM that the "
         "feedforward model needs for the measured speed exceeds 180 for 0.25 s. On the real robot this excess "
         "is 10 to 50 when moving freely and 270 to 360 when the robot is held. While blocked, the wheels slip, "
         "so the translation of the encoders is not integrated in the odometry (the rotation is still measured "
         "by the gyroscope)."])
P("While the reference is paused, the heading controller (and the position correction) bring the robot back, "
  "and then the trajectory continues from where it stopped. The position correction adds "
  "v = v<sub>traj</sub> cos e<sub>θ</sub> + 2 e<sub>along</sub> and ω += 12 v<sub>traj</sub> e<sub>lateral</sub> "
  "in the differential mode (Kanayama tracking terms) and a world velocity 2.5 (p<sub>ref</sub> − p) in the "
  "omnidirectional mode, limited to 0.25 m/s. These functions were used in the runs of Sections 6.5 to 6.7; the "
  "comparison of Sections 6.1 to 6.4 uses the heading controller alone, as required.")
FIG_HELD = figure(fig_held_old(), "Robot held by hand before the recovery was added (P without feedforward): the wheels "
       "kept turning (blue), the robot did not rotate and the reference kept advancing.", w=14.5)

P("5. Trajectories", H1)
P("Each trajectory is a sequence of segments (duration, v, ω) executed with trapezoidal profiles with S-shaped "
  "ramps (finite jerk) whose area is exact, so the distance and the angle of every segment are kept:")
table([["Trajectory", "Differential mode", "Omnidirectional mode"],
       ["Straight line", "1.0 m at v, θ<sub>ref</sub> = 0", "1.0 m at v, θ<sub>ref</sub> = 0"],
       ["Circle", "R = 0.40 m, ω = v/R (CCW), θ<sub>ref</sub> from 0 to 360°", "R = 0.40 m traced sideways, θ<sub>ref</sub> = 0"],
       ["Square", "4 sides of 0.60 m, stop, turn 90° in place at 2 rad/s", "4 sides in +X, +Y, −X, −Y without turning"]],
      [3.0, 6.8, 6.2], "Trajectories (v = 0.30, 0.45 or 0.60 m/s; peak acceleration 0.8 to 1.2 m/s²).")

P("6. Experiments with the physical robot", H1)
P("All the experiments were done on the floor on December 2, 2026, with the new chassis. The robot started each "
  "run still; the figures are generated from the recorded data. The \"final heading error\" is measured with the "
  "gyroscope (θ<sub>ref</sub> − θ<sub>gyro</sub> at the end) and the positions are the odometry estimate.")
P("6.1 Recorded variables (P controller)", H2)
for kind, cap in (("line", "Straight line, P heading controller, 0.3 m/s"),
                  ("circle", "Circle of radius 0.4 m, P heading controller, 0.3 m/s"),
                  ("square", "Square of side 0.6 m, P heading controller, 0.6 m/s")):
    rid = R_CMP[kind]["P"]
    s = S(rid)
    figure(fig_experiment(rid, kind), f"{cap} (run {rid}): desired and estimated orientation, orientation error, "
           f"reference and measured wheel speeds, linear and angular velocities and odometry. RMS heading error "
           f"{s['e_th_rms_deg']:.1f}°, final position error {s['final_pos_err_m'] * 100:.1f} cm.", w=16)
P("In the three trajectories the estimated orientation follows the reference closely. The wheel references "
  "change with the angular velocity requested by the controller and the wheel loops follow them with an RMS "
  "error of about 10 to 15 RPM. In the square, the wheels 2 and 3 have opposite signs on the sides and the same "
  "sign during the turns, as predicted by the model.")

P("6.2 Comparison: no control, P and PID", H2)
rows = [["Trajectory", "Controller", "v [m/s]", "RMS e<sub>θ</sub> [°]", "Max |e<sub>θ</sub>| [°]", "Final e<sub>θ</sub> [°]",
         "Path dev. RMS [cm]", "Final pos. error [cm]"]]
for kind in ("line", "circle", "square"):
    for h, rid in R_CMP[kind].items():
        s = S(rid)
        rows.append([kind.capitalize(), HLAB[h], f(s["params"]["v"], 2), f(s["e_th_rms_deg"]), f(s["e_th_max_deg"]),
                     f(th_final_err(s)), f(s["path_dev_rms_m"], 1, 100), f(s["final_pos_err_m"], 1, 100)])
table(rows, [1.9, 3.0, 1.4, 1.9, 2.0, 1.9, 2.1, 2.2], "Heading control off, P and PID (one run each, heading "
      "controller alone). The P square at 0.3 m/s was discarded (gyroscope bias change, Section 7), so the P run "
      "at 0.6 m/s is shown.")
figure(fig_compare(), "Circle and square without heading control, with P and with PID.", w=16)
sn, sp, si = (S(R_CMP["square"][h]) for h in ("none", "P", "PID"))
cn, cp, ci = (S(R_CMP["circle"][h]) for h in ("none", "P", "PID"))
P(f"Without heading control (Assignment 1), the robot follows the velocity references but nothing corrects the "
  f"deviations: in the square the turns in place are not exactly 90° (wheel slip and the dynamics of the "
  f"stop), the error accumulates to {sn['e_th_max_deg']:.0f}° and the robot ends {sn['final_pos_err_m'] * 100:.0f} cm "
  f"from the start. The P controller reduces the RMS heading error from {cn['e_th_rms_deg']:.1f}° to "
  f"{cp['e_th_rms_deg']:.1f}° in the circle and from {sn['e_th_rms_deg']:.1f}° to {sp['e_th_rms_deg']:.1f}° in "
  f"the square (even at twice the speed), and the final position error from {sn['final_pos_err_m'] * 100:.0f} to "
  f"{sp['final_pos_err_m'] * 100:.1f} cm.")

P("6.3 P vs PID (additional challenge)", H2)
P(f"With the feedforward of ω<sub>traj</sub>, the P controller already has a small error, and the PID reduces it "
  f"further: {ci['e_th_rms_deg']:.1f}° vs {cp['e_th_rms_deg']:.1f}° in the circle (same speed) and "
  f"{si['e_th_rms_deg']:.1f}° (0.3 m/s) vs {sp['e_th_rms_deg']:.1f}° (0.6 m/s) in the square; at 0.6 m/s the PID "
  f"square gave {S('square_PID_20261202_032229')['e_th_rms_deg']:.1f}° (Table 6). The integral term removes the small steady errors that remain after "
  "each turn (the P controller leaves a few degrees because the wheels have a dead zone at low speed), and the "
  "derivative term damps the end of the turns. The difference is larger without the feedforward: on the virtual "
  "robot the RMS error in the circle is 13.4° with P (the expected ω/K<sub>p</sub> ≈ 14°) and 4.1° with PID "
  "(simulation; this comparison was not repeated on the real robot). The cost of the PID is two more gains to "
  "tune and some overshoot after large errors (Section 6.4).")

P("6.4 Response to a disturbance", H2)
rows = [["Controller", "Max |e<sub>θ</sub>| [°]", "Final θ [°]", "Path dev. RMS [cm]", "Final pos. error [cm]"]]
for h, rid in R_DIST.items():
    s = S(rid)
    rows.append([HLAB[h], f(s["e_th_max_deg"]), f(s["final_th_gyro_deg"]), f(s["path_dev_rms_m"], 1, 100),
                 f(s["final_pos_err_m"], 1, 100)])
table(rows, [4.0, 2.6, 2.2, 3.2, 3.4], "Straight line with a yaw disturbance (2 rad/s added to the wheels during "
      "0.3 s at t = 1.2 s, not known by the controller).")
figure(fig_dist(), "Straight line with the disturbance: orientation and odometry.", w=16)
dn, dp, di = (S(R_DIST[h]) for h in ("none", "P", "PID"))
P(f"The disturbance turns the robot by 25 to 40°. Without control the robot keeps the new orientation "
  f"({dn['final_th_gyro_deg']:.0f}° at the end) and finishes {dn['final_pos_err_m'] * 100:.0f} cm away from the "
  f"end of the line. The P controller brings the error below 3° 0.6 s after the peak and ends at {dp['final_th_gyro_deg']:.1f}°; "
  f"the robot ends parallel to the line but displaced ({dp['final_pos_err_m'] * 100:.1f} cm), because a heading "
  f"controller corrects the orientation, not the position. The PID overshoots (about +4°) and takes longer to settle "
  f"(2.2 s), but the overshoot steers the robot back towards the line and it ends at "
  f"{di['final_pos_err_m'] * 100:.1f} cm.")

P("6.5 Higher speeds", H2)
rows = [["Run", "Trajectory", "Ctrl.", "v [m/s]", "RMS e<sub>θ</sub> [°]", "Max |e<sub>θ</sub>| [°]",
         "Final pos. error [cm]"]]
for kind, h, rid in R_SPEED:
    s = S(rid)
    rows.append([rid[-6:], kind, h, f(s["params"]["v"], 2), f(s["e_th_rms_deg"]), f(s["e_th_max_deg"]),
                 f(s["final_pos_err_m"], 1, 100)])
table(rows, [1.8, 2.1, 1.3, 1.7, 2.3, 2.3, 2.7], "Differential mode at 0.45 and 0.6 m/s (the last two runs with "
      "the position correction and recovery enabled).")
P("At 0.45 and 0.6 m/s the RMS heading error stays between 0.8° and 1.5° and no wheel saturates; the new "
  "chassis keeps the grip at these accelerations (1.0 to 1.2 m/s²).")

P("6.6 Orientation estimate: why the gyroscope is needed", H2)
se = S(R_EST)
figure(fig_estimation(), "Heading estimate during the square with P control.", w=15)
P(f"In this run the encoders alone integrate {se['final_th_enc_deg']:.0f}° for a square in which the gyroscope "
  f"measures {se['final_th_gyro_deg']:.0f}° and the BNO085 yaw {se['final_th_bno_deg']:.0f}°. Two effects explain "
  "it: during the fast turns in place the robot keeps rotating when the wheels are braked, and on the "
  "straight sides the rear wheel, which only corrects the heading and turns slowly, is dragged by its rollers and "
  "reports a false rotation. With a controller fed only by the encoders, the robot would end the square rotated "
  "by tens of degrees. The fused estimate follows the gyroscope; the yaw of the BNO085 (its own fusion, not "
  "used by the controller) agrees with the gyroscope within 1 to 2 % in 26 of the 27 runs with rotation. In the "
  "circles, the encoders underestimate the rotation by 3 to 7 %.")

P("6.7 Omnidirectional mode", H2)
rows = [["Run", "Trajectory", "Ctrl.", "v [m/s]", "RMS e<sub>θ</sub> [°]", "Max |e<sub>θ</sub>| [°]",
         "Path dev. RMS [cm]", "Final pos. error [cm]"]]
for rid in R_OMNI:
    s = S(rid)
    rows.append([rid[-6:], s["kind"], s["head"], f(s["params"]["v"], 2), f(s["e_th_rms_deg"]), f(s["e_th_max_deg"]),
                 f(s["path_dev_rms_m"], 1, 100), f(s["final_pos_err_m"], 1, 100)])
table(rows, [1.8, 1.9, 1.2, 1.5, 2.0, 2.1, 2.1, 2.2], "Omnidirectional mode (heading held at 0°, position "
      "correction enabled).")
figure(fig_omni(), "Omnidirectional square and circle: the robot translates while the heading controller keeps "
       "θ = 0°.", w=16)
P("Because the robot is holonomic, the same heading controller can keep the orientation constant while the "
  "robot moves in any direction: the square is done without stopping to turn (10.4 s instead of 16.2 s at "
  "0.45 m/s) and the circle is traced sideways. The heading stays within 2 to 5° and the final position error "
  "is below 1 cm.")

P("6.8 Recovery after being held or pushed", H2)
rows = [["Run", "Mode / ctrl.", "Event", "Max |e<sub>θ</sub>| [°]", "Paused [s]", "Final e<sub>θ</sub> [°]",
         "Final pos. error [cm]"]]
ev = {"square_PID_20261202_033618": "held at the start of the first side",
      "square_omni_P_20261202_033417": "held about 6 s on the third side",
      "square_omni_P_20261202_033440": "held and rotated by hand"}
for rid in R_REC:
    s = S(rid)
    rows.append([rid[-6:], f"{s.get('mode', 'diff')} / {s['head']}", ev[rid], f(s["e_th_max_deg"]),
                 f(s.get("paused_s")), f(th_final_err(s)), f(s["final_pos_err_m"], 1, 100)])
for rid in R_PUSH:
    s = S(rid)
    rows.append([rid[-6:], f"diff / {s['head']}", f"pushed during the {s['kind']}", f(s["e_th_max_deg"]),
                 f(s.get("paused_s")), f(th_final_err(s)), f(s["final_pos_err_m"], 1, 100)])
TAB_REC = table(rows, [1.8, 2.2, 3.9, 1.9, 1.6, 1.9, 2.3], "Runs in which the robot was held or pushed by hand on purpose.")
figure(fig_recovery(), "Recovery. Top: square (differential, PID), robot held and rotated about 60° at the start. "
       "Bottom: omnidirectional square (P), robot held for about 6 s. Red: blocked detected; grey: reference "
       "paused; dashed: time scale of the reference.", w=16)
P("When the robot is held, the blocked detector stops the reference within a fraction of a second; while it is "
  f"held, the error stays bounded instead of growing as in Figure {FIG_HELD}. When it is released, the controller first "
  "corrects the orientation (and the position), the reference ramps up again, and the trajectory is completed "
  "from where it stopped: the three squares ended with a final heading error below 2° and a final position "
  f"error below 1 cm. When the robot is only pushed (bottom rows of Table {TAB_REC}), the error does not reach the pause "
  "threshold and the heading controller alone corrects it in less than one second.")

P("7. Conclusions and limitations", H1)
P("An orientation control system was implemented on top of the wheel speed controllers of Assignment 1. The "
  "orientation is estimated by fusing the gyroscope and the encoders with a Kalman filter, a P controller (and a "
  "PID as the additional challenge) computes the angular velocity reference from the normalized orientation "
  "error, and the differential kinematic model converts it, with the linear velocity, into the wheel references. "
  "With the controller the robot followed the line, the circle and the square with RMS heading errors of about "
  f"1 to 2° (P) and below 1° (PID), against {cn['e_th_rms_deg']:.0f} to {sn['e_th_rms_deg']:.0f}° without "
  "control, and corrected a 25 to 40° disturbance in less than one second (P). The extensions allow the robot to move as an "
  "omnidirectional robot with the heading held constant and to resume the trajectory after being blocked or "
  "pushed.")
bullets([
    "A heading controller alone does not correct the position: after a disturbance the robot ends parallel to "
    "the path but displaced. The position correction of Section 4.3 reduces this, but the positions are still "
    "the odometry estimate, which drifts with wheel slip.",
    "The encoders are not a reliable heading sensor on this robot (3 to 9 % error per turn); the orientation "
    "depends on the gyroscope. In one run (square, P, 0.3 m/s) the gyroscope integrated 366° while the BNO085 yaw "
    "and the encoders gave 287° and 271°, and with the robot stopped at the end it still integrated about 3 °/s: "
    "the gyroscope bias changed during the run (the BNO085 recalibrates its gyroscope online). That run was "
    "excluded. Using the BNO085 yaw as an absolute heading measurement in the Kalman filter would detect and "
    "correct this drift.",
    "While the robot is blocked and before the detector reacts (0.25 s), the slipping wheels add a few "
    "centimeters of false displacement to the odometry.",
    "The wheel diameter was not measured directly; the factor k<sub>lin</sub> absorbs it. The feedforward must "
    "be recalibrated on every floor.",
    "Large gains are limited by the 40 ms actuation delay and the wheel loops; K<sub>p</sub> above about 4 "
    "started to oscillate.",
])

P("References", H1)
P("[1] L. H. Ríos G. and M. Bueno L., \"Modelo Matemático para un Robot Móvil,\" <i>Scientia et Technica</i>, "
  "vol. XIV, no. 38, pp. 13–18, Universidad Tecnológica de Pereira, 2008.")
P("[2] Y. Kanayama, Y. Kimura, F. Miyazaki and T. Noguchi, \"A stable tracking control method for an autonomous "
  "mobile robot,\" in <i>Proc. IEEE Int. Conf. Robotics and Automation</i>, 1990, pp. 384–389.")
P("[3] Source code and run data: github.com/Ferchito1974/Robot_Autonomo (folder Mobile_Final).")


def on_page(c, doc):
    if doc.page == 1:
        return
    c.saveState()
    c.setFont("TR", 10)
    c.drawCentredString(letter[0] / 2, 1.3 * cm, str(doc.page))
    c.restoreState()


doc = SimpleDocTemplate(OUT, pagesize=letter, leftMargin=2.7 * cm, rightMargin=2.7 * cm, topMargin=2.5 * cm,
                        bottomMargin=2.3 * cm, title=TITLE)
doc.build(story, onFirstPage=on_page, onLaterPages=on_page)
print("PDF:", OUT, "| figures:", nfig[0], "| tables:", ntab[0])
