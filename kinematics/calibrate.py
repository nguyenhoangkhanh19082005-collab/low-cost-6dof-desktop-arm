"""Servo calibration of the real robot from touch points.

Why: the solver is exact, but each servo has its own horn offset (up to half a spline tooth,
~7-9 deg) and slope error (~5 %). Uncalibrated, the gripper can miss by 4 cm; calibrated,
the error drops to the servo repeatability (~4-5 mm). See error_budget.py.

How (no measuring tools needed):
  1. python calibrate.py sheet      -> out/calibration_sheet.pdf (print at 100 %, A4 portrait)
     Cut the paper along the printed arc and push the cut against the Base flange,
     centre line pointing straight ahead. Tape it to the table.
  2. python calibrate.py plan       -> calibration_data.csv with the starting servo angles
  3. On the robot: close the gripper, jog each joint until the jaw tips touch each cross,
     with the requested approach (top-down or 45 deg). Write the 6 servo angles into the CSV.
  4. python calibrate.py fit        -> fits TRIM and SCALE, writes calibration.json,
     prints the residual error. kinematics.py loads calibration.json automatically.

  python calibrate.py simulate      -> self-test on 200 virtual robots with random servo errors

The robot x axis is defined by the sheet centre line; any small rotation of the sheet is
absorbed by the J1 trim, so objects placed relative to the sheet are reached correctly.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

import numpy as np
from scipy.optimize import least_squares

import kinematics as K

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_CSV = os.path.join(HERE, "calibration_data.csv")
SHEET_PDF = os.path.join(HERE, "out", "calibration_sheet.pdf")

BASE_R = 61.0                 # Base flange radius + 0.4 mm clearance for the paper notch
NOTCH_OFFSET = 30.0           # J1 axis sits this far beyond the top edge of the sheet (mm)
FIT_SCALE = [0, 1, 2, 4]      # joints whose slope is fitted (J4 barely moves in the plan)
TOUCH_J6 = K.J6_CLOSE_MIN     # gripper fully closed: the jaw tips form a pointer

DOWN = np.array([0.0, 0.0, -1.0])


def _tilted(x, y):
    """Approach tilted 45 deg, pointing away from the robot."""
    u = np.array([x, y, 0.0]) / np.hypot(x, y)
    return (u + DOWN) / np.linalg.norm(u + DOWN)


def plan_targets() -> list:
    """(id, point on the paper (x, y, 0), approach) - deterministic, shared by sheet / plan / fit."""
    cand = []
    for x in (120, 180, 235):
        for y in (-70, 0, 70):
            cand.append((x, y, DOWN))
    for x, y in ((150, -50), (150, 50), (200, 0)):
        cand.append((x, y, _tilted(x, y)))
    out = []
    for x, y, a in cand:
        p = np.array([x, y, 0.0])
        try:
            K.ik(p - K.TIP_BEYOND_TCP * a, a, TOUCH_J6, check_collision=False)
        except K.IKError:
            continue
        out.append((f"T{len(out) + 1:02d}", p, a))
    return out


# ---------------------------------------------------------------- model
def unpack(theta):
    trim = theta[:5]
    scale = np.ones(5)
    scale[FIT_SCALE] = theta[5:]
    return trim, scale


def servo_to_q(s, trim, scale):
    return (np.asarray(s, float)[:5] - 90.0 - trim) / (K.DIR[:5] * scale)


def residuals(theta, servo, pts):
    trim, scale = unpack(theta)
    return np.concatenate([K.tip_position(servo_to_q(s, trim, scale), TOUCH_J6) - p
                           for s, p in zip(servo, pts)])


def fit(servo, pts):
    theta0 = np.r_[np.zeros(5), np.ones(len(FIT_SCALE))]
    lo = np.r_[np.full(5, -20.0), np.full(len(FIT_SCALE), 0.8)]
    hi = np.r_[np.full(5, 20.0), np.full(len(FIT_SCALE), 1.2)]
    r = least_squares(residuals, theta0, bounds=(lo, hi), args=(servo, pts), x_scale="jac")
    trim, scale = unpack(r.x)
    err = np.linalg.norm(residuals(r.x, servo, pts).reshape(-1, 3), axis=1)
    return trim, scale, err


# ---------------------------------------------------------------- commands
def cmd_plan(_):
    with open(DATA_CSV, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["target", "x_mm", "y_mm", "approach", "s1", "s2", "s3", "s4", "s5", "s6"])
        for tid, p, a in plan_targets():
            q = K.ik(p - K.TIP_BEYOND_TCP * a, a, TOUCH_J6, check_collision=False)
            s = K.joint_to_servo_deg(q, TOUCH_J6)
            w.writerow([tid, f"{p[0]:.0f}", f"{p[1]:.0f}", "top-down" if a[2] < -0.99 else "45deg",
                        *[f"{v:.1f}" for v in s]])
    print(f"Wrote {DATA_CSV}: start values from the current calibration. "
          "Replace s1..s6 with the angles that make the jaw tips touch each cross.")


def read_data(path):
    servo, pts = [], []
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            servo.append([float(row[f"s{i}"]) for i in range(1, 7)])
            pts.append([float(row["x_mm"]), float(row["y_mm"]), 0.0])
    return np.array(servo), np.array(pts)


def cmd_fit(args):
    servo, pts = read_data(args.data)
    if len(servo) < 8:
        sys.exit("Need at least 8 touch points.")
    before = np.linalg.norm(residuals(np.r_[K.TRIM[:5], K.SCALE[FIT_SCALE]], servo, pts).reshape(-1, 3), axis=1)
    trim, scale, err = fit(servo, pts)
    print(f"Touch points: {len(servo)}")
    print(f"Error before fit: mean {before.mean():.1f} mm, max {before.max():.1f} mm")
    print(f"Error after fit : mean {err.mean():.1f} mm, max {err.max():.1f} mm")
    print("TRIM  (deg):", np.round(trim, 2).tolist())
    print("SCALE      :", np.round(scale, 4).tolist())
    if err.max() > 8:
        print("WARNING: residual above 8 mm - re-check the touch with the largest error:",
              int(np.argmax(err)) + 1)
    K.TRIM[:5], K.SCALE[:5] = trim, scale
    K.save_calibration(note=f"fitted from {len(servo)} touch points, residual max {err.max():.1f} mm")
    print("Saved", K.CALIBRATION_FILE)


def cmd_simulate(args):
    """Virtual robots with random servo errors; the operator touches each cross within the
    servo play and +-1 mm by eye. Reports the grasp error before and after calibration."""
    from error_budget import BACKLASH_DEG, DEADBAND_DEG, HALF_TOOTH_DEG, targets
    rng = np.random.default_rng(args.seed)
    plan = plan_targets()
    test = targets()
    play = (DEADBAND_DEG + BACKLASH_DEG) / 2
    before, after, resid = [], [], []
    for _ in range(args.robots):
        t_trim = rng.uniform(-HALF_TOOTH_DEG, HALF_TOOTH_DEG)
        t_scale = 1 + rng.uniform(-0.05, 0.05, 5)
        servo, pts = [], []
        for _, p, a in plan:
            seen = p + np.r_[rng.uniform(-1, 1, 2), 0]                       # visual alignment
            q = K.ik(seen - K.TIP_BEYOND_TCP * a, a, TOUCH_J6, check_collision=False)
            q = q + rng.uniform(-play, play)                                  # servo play
            servo.append(np.r_[90 + K.DIR[:5] * t_scale * q + t_trim, 90])
            pts.append(p)
        trim, scale, err = fit(np.array(servo), np.array(pts))
        resid.append(err.max())
        for p, q in test:
            for est_trim, est_scale, bucket in ((np.zeros(5), np.ones(5), before), (trim, scale, after)):
                s = 90 + K.DIR[:5] * est_scale * q + est_trim                 # command sent
                q_true = (s - 90 - t_trim) / (K.DIR[:5] * t_scale) + rng.uniform(-play, play)
                bucket.append(np.linalg.norm(K.fk(q_true)[0] - p))
    before, after = np.array(before), np.array(after)
    print(f"{len(plan)} touch points, {args.robots} virtual robots, {len(test)} test grasps each")
    print(f"Grasp error without calibration: median {np.median(before):.1f} mm, 95 % {np.percentile(before, 95):.1f} mm")
    print(f"Grasp error after calibration  : median {np.median(after):.1f} mm, 95 % {np.percentile(after, 95):.1f} mm")
    print(f"Fit residual (max per robot)   : median {np.median(resid):.1f} mm")


def cmd_sheet(_):
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.units import mm
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.pdfgen import canvas

    pdfmetrics.registerFont(TTFont("Arial", "C:/Windows/Fonts/arial.ttf"))
    pdfmetrics.registerFont(TTFont("ArialB", "C:/Windows/Fonts/arialbd.ttf"))
    W, H = A4
    os.makedirs(os.path.dirname(SHEET_PDF), exist_ok=True)
    c = canvas.Canvas(SHEET_PDF, pagesize=A4)
    c.setTitle("robot6dof - calibration sheet")

    # robot y (left) maps to the reader's right when the sheet top faces the robot
    def P(x, y):
        return W / 2 + y * mm, H - (x - NOTCH_OFFSET) * mm

    # notch: arc of the Base flange
    c.setLineWidth(0.8)
    c.setDash(4, 2)
    cx, cy = P(0, 0)
    c.circle(cx, cy, BASE_R * mm, stroke=1, fill=0)
    c.setDash()
    c.setFont("ArialB", 9)
    c.drawCentredString(cx, cy - (BASE_R + 6) * mm, "CẮT THEO ĐƯỜNG ĐỨT NÉT  ·  phía robot  ·  đặt vết cắt sát vành đế Base")
    # centre line
    c.setLineWidth(0.4)
    c.setDash(1, 2)
    c.line(W / 2, cy - (BASE_R + 9) * mm, W / 2, 12 * mm)
    c.setDash()
    c.setFont("Arial", 7)
    c.drawString(W / 2 + 2, 14 * mm, "trục x robot (hướng thẳng phía trước)")

    for tid, p, a in plan_targets():
        x, y = P(p[0], p[1])
        c.setLineWidth(0.6)
        c.line(x - 6 * mm, y, x + 6 * mm, y)
        c.line(x, y - 6 * mm, x, y + 6 * mm)
        c.circle(x, y, 2.5 * mm)
        c.setFont("ArialB", 8)
        c.drawString(x + 3 * mm, y + 3 * mm, tid)
        c.setFont("Arial", 6.5)
        lab = "từ trên xuống" if a[2] < -0.99 else "nghiêng 45° theo mũi tên"
        if a[2] > -0.99:                                   # arrow: horizontal part of the approach
            ux, uy = a[1], -a[0]                           # page direction of (x, y) = (down, right)
            n = np.hypot(ux, uy)
            ex, ey = x + 11 * mm * ux / n, y + 11 * mm * uy / n
            c.line(x, y, ex, ey)
            c.line(ex, ey, ex - 2 * mm * (ux - 0.5 * uy) / n, ey - 2 * mm * (uy + 0.5 * ux) / n)
            c.line(ex, ey, ex - 2 * mm * (ux + 0.5 * uy) / n, ey - 2 * mm * (uy - 0.5 * ux) / n)
        c.drawString(x + 3 * mm, y - 5.5 * mm, f"x{p[0]:.0f} y{p[1]:+.0f}  {lab}")

    # 100 mm check ruler
    x0, y0 = 20 * mm, 17 * mm
    c.setLineWidth(0.6)
    c.line(x0, y0, x0 + 100 * mm, y0)
    for k in range(11):
        h = 3 * mm if k % 5 == 0 else 1.8 * mm
        c.line(x0 + k * 10 * mm, y0, x0 + k * 10 * mm, y0 + h)
    c.setFont("Arial", 7)
    c.drawString(x0, y0 - 9, "Thước kiểm tra: phải dài đúng 100 mm (in 100 %, tắt 'Fit to page')")
    c.setFont("ArialB", 11)
    c.drawString(20 * mm, 32 * mm, "robot6dof · Tờ hiệu chỉnh servo")
    c.setFont("Arial", 7.5)
    c.drawString(20 * mm, 28 * mm, "Đóng kín tay kẹp, chỉnh từng khớp cho mũi 2 má kẹp chạm tâm dấu +; "
                                   "ghi 6 góc servo vào calibration_data.csv.")
    c.drawString(20 * mm, 25 * mm, "Điểm nghiêng 45°: mũi tên là hướng nghiêng của tay kẹp (mũi kẹp chĩa ra xa robot).")
    c.showPage()
    c.save()
    print("Sheet ->", SHEET_PDF)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("sheet").set_defaults(fn=cmd_sheet)
    sub.add_parser("plan").set_defaults(fn=cmd_plan)
    f = sub.add_parser("fit")
    f.add_argument("data", nargs="?", default=DATA_CSV)
    f.set_defaults(fn=cmd_fit)
    s = sub.add_parser("simulate")
    s.add_argument("--robots", type=int, default=200)
    s.add_argument("--seed", type=int, default=0)
    s.set_defaults(fn=cmd_simulate)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
