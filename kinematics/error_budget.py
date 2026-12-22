"""Positioning-accuracy budget of the arm (Monte Carlo over the working area).

The solver itself is exact (round-trip error ~1e-12 mm). The real error comes from the
hobby servos, which are open-loop: the controller only knows the commanded angle.
This script propagates realistic joint-angle errors to the gripper position.

Assumptions (state of the art for MG996R / MG90S, to be re-measured on the real robot):
  * dead band       MG996R 5 us, MG90S 10 us   (1 deg ~ 11.1 us with 500-2500 us for 180 deg)
  * gear backlash   MG996R 1.0 deg, MG90S 1.5 deg (total play)
  * horn spline     25-tooth MG996R spline = 14.4 deg/tooth, MG90S 20-tooth = 18 deg/tooth;
                    the horn can sit up to half a tooth off -> fixed by TRIM calibration
  * scale error     pulse-to-angle slope of an uncalibrated servo: +-5 %

Run:  python error_budget.py      -> table in the console + out/sai_so_vi_tri.png
"""
from __future__ import annotations

import os

import sys

import numpy as np

import kinematics as K

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
US_PER_DEG = (K.PULSE_MAX_US - K.PULSE_MIN_US) / 180.0
DEADBAND_DEG = np.array([5, 5, 5, 10, 10]) / US_PER_DEG
BACKLASH_DEG = np.array([1.0, 1.0, 1.0, 1.5, 1.5])
HALF_TOOTH_DEG = np.array([7.2, 7.2, 7.2, 9.0, 9.0])

SCENARIOS = {
    # name: (fixed offset bound deg, scale error bound)
    "Chưa hiệu chỉnh": (HALF_TOOTH_DEG, 0.05),
    "Hiệu chỉnh 90° bằng mắt (TRIM)": (np.full(5, 1.5), 0.05),
    "Hiệu chỉnh đầy đủ (calibrate.py)": (np.full(5, 0.4), 0.005),
}


def targets() -> list:
    """Typical work: top-down grasps on the table at z = 30 mm plus some side approaches."""
    pts = []
    for r in np.arange(110, 241, 20):
        for th in np.radians(np.arange(-80, 81, 20)):
            pts.append(((r * np.cos(th), r * np.sin(th), 30.0), (0, 0, -1)))
    for x in (150, 200, 250):
        for z in (60, 120, 180):
            pts.append(((x, 0.0, z), (1, 0, 0)))
    out = []
    for p, a in pts:
        try:
            out.append((np.array(p), K.ik(p, a)))
        except K.IKError:
            pass
    return out


def simulate(cases, offset_bound, scale_bound, n=300, seed=0):
    """Return (positioning error, repeatability) samples in mm."""
    rng = np.random.default_rng(seed)
    pos, rep = [], []
    for p, q in cases:
        for _ in range(n // 10):
            off = rng.uniform(-offset_bound, offset_bound)              # fixed per robot build
            scale = rng.uniform(-scale_bound, scale_bound, 5)
            for _ in range(10):
                rnd = rng.uniform(-1, 1, 5) * (DEADBAND_DEG + BACKLASH_DEG) / 2   # changes every move
                qa = q + off + scale * q + rnd
                pos.append(np.linalg.norm(K.fk(qa)[0] - p))
                rep.append(np.linalg.norm(K.fk(q + rnd)[0] - K.fk(q)[0]))
    return np.array(pos), np.array(rep)


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8")
    cases = targets()
    print(f"{len(cases)} target poses in the working area\n")
    print(f"{'Scenario':36s} {'median':>8s} {'95 %':>8s} {'max':>8s}   (mm)")
    results = {}
    rep = None
    for name, (ob, sb) in SCENARIOS.items():
        e, rep = simulate(cases, ob, sb)
        results[name] = e
        print(f"{name:36s} {np.median(e):8.1f} {np.percentile(e, 95):8.1f} {e.max():8.1f}")
    print(f"{'Repeatability (same point again)':36s} {np.median(rep):8.1f} {np.percentile(rep, 95):8.1f} "
          f"{rep.max():8.1f}")

    # sensitivity: TCP displacement per 1 deg on each joint, averaged over targets
    sens = np.zeros(5)
    for p, q in cases:
        for j in range(5):
            dq = np.zeros(5)
            dq[j] = 1.0
            sens[j] += np.linalg.norm(K.fk(q + dq)[0] - K.fk(q)[0]) / len(cases)
    print("\nTCP displacement per 1 deg error (mean): " + ", ".join(f"J{j + 1} {s:.1f} mm" for j, s in enumerate(sens)))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    bins = np.linspace(0, 40, 81)
    for (name, e), col in zip(results.items(), ("#c0392b", "#e67e22", "#1d4e89")):
        ax[0].hist(e, bins, alpha=.6, color=col, label=f"{name}: 95 % ≤ {np.percentile(e, 95):.1f} mm")
    ax[0].hist(rep, bins, alpha=.6, color="#27ae60", label=f"Độ lặp lại: 95 % ≤ {np.percentile(rep, 95):.1f} mm")
    ax[0].set_xlabel("Sai số vị trí tâm kẹp (mm)")
    ax[0].set_ylabel("Số lần mô phỏng")
    ax[0].set_title("Sai số vị trí theo mức hiệu chỉnh servo")
    ax[0].legend(fontsize=8)
    ax[0].grid(alpha=.3)
    ax[1].bar([f"J{j + 1}" for j in range(5)], sens, color="#1d4e89")
    for j, s in enumerate(sens):
        ax[1].text(j, s + 0.1, f"{s:.1f}", ha="center")
    ax[1].set_ylim(0, sens.max() * 1.18)
    ax[1].set_ylabel("mm dịch chuyển / 1° sai lệch")
    ax[1].set_title("Độ nhạy: 1° sai ở mỗi khớp làm tâm kẹp lệch bao nhiêu")
    ax[1].grid(alpha=.3, axis="y")
    plt.tight_layout()
    os.makedirs(OUT, exist_ok=True)
    plt.savefig(os.path.join(OUT, "sai_so_vi_tri.png"), dpi=100)


if __name__ == "__main__":
    main()
