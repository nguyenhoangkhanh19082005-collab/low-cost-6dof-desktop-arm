"""Kinematics of the robot6dof arm: 5 positioning joints (J1-J5) and a parallel gripper (J6).

Pure numpy, closed-form, no iteration - written to be ported 1:1 to C++ on the ESP32.

Base frame
    origin  J1 axis on the table (bottom face of the Base part)
    x       forward (the direction the arm points in the assembly pose)
    y       left, seen from behind the robot
    z       up
    units   millimetres; public functions take and return degrees

Zero pose (all joints 0 deg) = assembly pose = every servo at 90 deg. Positive rotation:
    J1  about +z            counter-clockwise seen from above
    J2  about +y            upper arm (Arm 01) leans forward
    J3  about +y            forearm pitches down
    J4  about forearm axis  right-hand rule, thumb pointing forward
    J5  about +y (wrist)    gripper pitches down
    J6  gripper             positive = open; does not change the tool orientation

All geometry was measured on the CAD assembly (see cad_bridge.py); tests/ check it against
an independently parsed URDF and against the CAD meshes.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

# ---------------------------------------------------------------- geometry (mm, base frame, zero pose)
P_J2 = np.array([13.743, -1.205, 97.452])     # a point on the J2 axis
P_J3 = np.array([-9.902, -1.199, 215.102])    # a point on the J3 axis
P_W = np.array([106.798, 12.501, 202.630])    # wrist centre = intersection of the J4 and J5 axes
AX_J4 = np.array([0.99805, 0.0, -0.06250])    # J4 axis (along the forearm)
AX_J5 = np.array([0.0, 1.0, 0.0])             # J5 axis
AX_Y = np.array([0.0, 1.0, 0.0])
AX_Z = np.array([0.0, 0.0, 1.0])
AX_J4 /= np.linalg.norm(AX_J4)

# Parallel-linkage gripper (dimensions from wrist_6dof/wrist_cad.py, measured along the J4 axis)
GRIP = dict(XG=53.0, CRANK_L=24.0, GCD=17.5, PSI_REF=40.0, P_IN=14.9617, PAD_X0=17.0, PAD_X1=39.0, A_J5=25.5)
J6_OPEN_MAX, J6_CLOSE_MIN = 40.0, -33.0       # J6 travel (deg from the assembly pose)
TIP_BEYOND_TCP = 11.0                         # jaw tips stick out this far past the TCP (mm)

# Joint limits (deg from the zero pose). 180-degree servos give +-90; narrow them if a joint
# touches the robot body before reaching the end stop.
LIMITS = np.array([[-90, 90], [-90, 90], [-90, 90], [-90, 90], [-90, 90]], float)

# Named poses (see poses.py for how they were chosen)
#   PARK   arm folded low in front of the base, gripper ~25 mm above the table (J2 load 8 % of
#          stall). Servos have no brake: after a power cut the arm can only sink onto the table.
#          Firmware boots into it and parks before shutting down.
#   READY  gripper 90 mm above the table, 160 mm in front, pointing down, jaws open.
PARK_Q = np.array([0.0, 25.0, 42.0, 0.0, -10.0])
PARK_J6 = 0.0
READY_TCP, READY_APPROACH, READY_J6 = np.array([160.0, 0.0, 90.0]), np.array([0.0, 0.0, -1.0]), 30.0

# ---------------------------------------------------------------- servo calibration
# servo_deg = 90 + DIR * SCALE * joint_deg + TRIM
#   DIR    +1 / -1, depends on how the servo is mounted
#   SCALE  true slope of the servo (1.0 = exactly 1 deg per commanded deg)
#   TRIM   horn / spline offset in degrees
# Values are loaded from calibration.json when it exists (written by calibrate.py).
DIR = np.ones(6)
SCALE = np.ones(6)
TRIM = np.zeros(6)
PULSE_MIN_US, PULSE_MAX_US = 500.0, 2500.0     # pulse width for servo 0 deg and 180 deg
CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


def load_calibration(path: str = CALIBRATION_FILE) -> bool:
    """Load DIR / SCALE / TRIM / pulse range / joint limits from a JSON file. Returns True if loaded."""
    global PULSE_MIN_US, PULSE_MAX_US
    if not os.path.exists(path):
        return False
    with open(path, encoding="utf-8") as f:
        c = json.load(f)
    DIR[:] = c.get("dir", DIR)
    SCALE[:] = c.get("scale", SCALE)
    TRIM[:] = c.get("trim_deg", TRIM)
    PULSE_MIN_US = float(c.get("pulse_min_us", PULSE_MIN_US))
    PULSE_MAX_US = float(c.get("pulse_max_us", PULSE_MAX_US))
    if "joint_limits_deg" in c:
        LIMITS[:] = np.asarray(c["joint_limits_deg"], float)
    return True


def save_calibration(path: str = CALIBRATION_FILE, note: str = "") -> None:
    data = {"dir": DIR.tolist(), "scale": np.round(SCALE, 5).tolist(), "trim_deg": np.round(TRIM, 3).tolist(),
            "pulse_min_us": PULSE_MIN_US, "pulse_max_us": PULSE_MAX_US, "joint_limits_deg": LIMITS.tolist(),
            "note": note}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)


# ---------------------------------------------------------------- basic maths
def rot(axis, ang: float) -> np.ndarray:
    """3x3 rotation about a unit axis by ``ang`` radians (Rodrigues)."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * (k @ k)


def tf_about(axis, point, ang: float) -> np.ndarray:
    """4x4 transform: rotation by ``ang`` radians about the line through ``point`` along ``axis``."""
    T = np.eye(4)
    R = rot(axis, ang)
    T[:3, :3] = R
    T[:3, 3] = point - R @ point
    return T


def _wrap(x: float) -> float:
    return (x + math.pi) % (2 * math.pi) - math.pi


def _wrap_deg(x: float) -> float:
    return (x + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- gripper
def gripper_psi(j6_deg: float) -> float:
    return math.radians(GRIP["PSI_REF"] - j6_deg)


def gripper_gap(j6_deg: float) -> float:
    """Distance between the two jaw pads (mm) for a J6 angle."""
    g = GRIP
    return 2 * (g["GCD"] / 2 + g["CRANK_L"] * math.cos(gripper_psi(j6_deg)) - g["P_IN"])


def gripper_j6_for_gap(gap_mm: float) -> float:
    """J6 angle (deg) that opens the jaws to ``gap_mm``; clamped to the J6 travel."""
    g = GRIP
    c = (gap_mm / 2 - g["GCD"] / 2 + g["P_IN"]) / g["CRANK_L"]
    c = max(-1.0, min(1.0, c))
    j6 = g["PSI_REF"] - math.degrees(math.acos(c))
    return max(J6_CLOSE_MIN, min(J6_OPEN_MAX, j6))


def tcp_length(j6_deg: float = 10.0) -> float:
    """Wrist centre -> TCP (middle of the jaw pads) along the tool axis. Varies slightly with J6."""
    g = GRIP
    x = g["XG"] + g["CRANK_L"] * math.sin(gripper_psi(j6_deg)) + (g["PAD_X0"] + g["PAD_X1"]) / 2
    return x - g["A_J5"]


# ---------------------------------------------------------------- forward kinematics
def joint_frames(q_deg) -> list:
    """Cumulative 4x4 transforms T1..T5 (link k moves with Tk) for joint angles q (deg)."""
    q = np.radians(np.asarray(q_deg, float)[:5])
    screws = [(AX_Z, np.zeros(3)), (AX_Y, P_J2), (AX_Y, P_J3), (AX_J4, P_W), (AX_J5, P_W)]
    T = np.eye(4)
    out = []
    for (ax, p), th in zip(screws, q):
        T = T @ tf_about(ax, p, th)
        out.append(T.copy())
    return out


def fk(q_deg, j6_deg: float = 10.0):
    """Forward kinematics.

    Returns (p, a, R): TCP position (mm), tool approach direction ``a`` (unit vector from the
    wrist towards the jaws) and the 3x3 tool orientation whose columns are [a, J5 axis, a x J5 axis].
    """
    T5 = joint_frames(q_deg)[-1]
    R = T5[:3, :3]
    a = R @ AX_J4
    w = R @ P_W + T5[:3, 3]
    p = w + tcp_length(j6_deg) * a
    y5 = R @ AX_J5
    return p, a, np.stack([a, y5, np.cross(a, y5)], 1)


def tip_position(q_deg, j6_deg: float = J6_CLOSE_MIN) -> np.ndarray:
    """Position of the jaw tips (used as a pointer during calibration)."""
    p, a, _ = fk(q_deg, j6_deg)
    return p + TIP_BEYOND_TCP * a


def wrist_center(q_deg) -> np.ndarray:
    T = joint_frames(q_deg)[2]
    return T[:3, :3] @ P_W + T[:3, 3]


# ---------------------------------------------------------------- collision check
# The moving body is represented by convex-hull points taken from the CAD (robot_hull.py).
# Table: z = 0. Base: cylinder r <= 61, z <= 56. Waist (turns with J1): r <= 49, z <= 122.
from robot_hull import HULL_FOREARM, HULL_GRIPPER, HULL_WRIST  # noqa: E402

TABLE_MARGIN = 3.0                                         # mm, also covers the jaws opening wider
OBSTACLES = [(61.0 + 6.0, 56.0), (49.0 + 6.0, 122.0)]      # (radius, height) + 6 mm clearance


def body_points(q_deg) -> np.ndarray:
    """Hull points of forearm, wrist and gripper at pose q (mm, base frame)."""
    Ts = joint_frames(q_deg)
    out = [H @ T[:3, :3].T + T[:3, 3] for H, T in ((HULL_FOREARM, Ts[2]), (HULL_WRIST, Ts[3]),
                                                    (HULL_GRIPPER, Ts[4]))]
    return np.concatenate(out)


def collision(q_deg, j6_deg: float = 10.0):
    """None when the pose is safe, otherwise a short description of the collision."""
    pts = body_points(q_deg)
    if pts[:, 2].min() < TABLE_MARGIN:
        return f"arm touches the table (lowest point z = {pts[:, 2].min():.0f} mm)"
    r = np.hypot(pts[:, 0], pts[:, 1])
    for radius, height in OBSTACLES:
        if np.any((r < radius) & (pts[:, 2] < height)):
            return "arm hits the base / waist"
    return None


# ---------------------------------------------------------------- inverse kinematics
D_OFF = P_W[1]                         # lateral offset of the wrist centre from the J1 plane (12.5 mm)
_V2 = (P_J3 - P_J2)[[0, 2]]            # upper arm in the arm plane (x, z)
_V3 = (P_W - P_J3)[[0, 2]]             # elbow -> wrist centre


def _ry(v, th: float) -> np.ndarray:
    """Rotate an (x, z) vector about +y (same convention as rot(AX_Y, th))."""
    c, s = math.cos(th), math.sin(th)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])


def _ang(v) -> float:
    return math.atan2(v[1], v[0])


class IKError(ValueError):
    """The requested pose cannot be reached (out of reach, joint limit or collision)."""


def ik_all(p, a, j6_deg: float = 10.0, q4_prev: float = 0.0) -> list:
    """All inverse-kinematics solutions, limits not checked.

    Up to 8: J1 front/back x elbow up/down x wrist flip. Returns a list of (q_deg, elbow_up).
    """
    p = np.asarray(p, float)
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    w = p - tcp_length(j6_deg) * a                     # wrist centre
    r2 = w[0] ** 2 + w[1] ** 2
    if r2 < D_OFF ** 2 + 1e-9:
        raise IKError("target too close to the J1 axis")
    rho = math.sqrt(r2 - D_OFF ** 2)
    out = []
    v2, v3 = _V2, _V3
    A = v2[0] * v3[0] + v2[1] * v3[1]
    B = v2[0] * v3[1] - v2[1] * v3[0]
    R_ = math.hypot(A, B)
    for sgn in (1.0, -1.0):                            # wrist centre in front of / behind J1
        # J1: the wrist centre always sits D_OFF to the left of the plane containing J2 and J3
        q1 = math.atan2(w[1], w[0]) - math.atan2(D_OFF, sgn * rho)
        wl = rot(AX_Z, q1).T @ w
        # J2, J3: planar two-link problem in the arm plane
        Dv = np.array([wl[0], wl[2]]) - P_J2[[0, 2]]
        k = (Dv @ Dv - v2 @ v2 - v3 @ v3) / 2
        if abs(k) > R_:
            continue
        base = math.atan2(B, A)
        dlt = math.acos(k / R_)
        pair = []
        for q3 in (base + dlt, base - dlt):
            q2 = _ang(v2 + _ry(v3, q3)) - _ang(Dv)
            pair.append((_wrap(q2), _wrap(q3), (P_J2[[0, 2]] + _ry(v2, _wrap(q2)))[1]))
        zmax = max(e[2] for e in pair)
        for q2, q3, elbow_z in pair:
            # J4, J5: tool direction expressed in the wrist frame before J4/J5 rotate
            R3 = rot(AX_Z, q1) @ rot(AX_Y, q2 + q3)
            XW, ZW = AX_J4, AX_J5
            YW = np.cross(ZW, XW)
            al = R3.T @ a
            aw = np.array([al @ XW, al @ YW, al @ ZW])  # = (cos q5, sin q5 cos q4, sin q5 sin q4)
            s5 = math.hypot(aw[1], aw[2])
            if s5 < 1e-6:                               # wrist singularity: keep the previous J4
                wr = [(math.radians(q4_prev), 0.0 if aw[0] > 0 else math.pi)]
            else:
                q4 = math.atan2(aw[2], aw[1])
                q5 = math.atan2(s5, aw[0])
                wr = [(q4, q5), (_wrap(q4 + math.pi), -q5)]
            for q4, q5 in wr:
                q = np.array([_wrap_deg(v) for v in np.degrees([q1, q2, q3, q4, q5])])
                out.append((q, elbow_z >= zmax - 1e-9))
    if not out:
        raise IKError("target out of reach")
    return out


def in_limits(q) -> bool:
    return all(LIMITS[i, 0] - 1e-6 <= q[i] <= LIMITS[i, 1] + 1e-6 for i in range(5))


def ik(p, a, j6_deg: float = 10.0, elbow_up=True, q4_prev: float = 0.0, q_ref=None,
       check_limits: bool = True, check_collision: bool = True) -> np.ndarray:
    """Inverse kinematics: joint angles (deg, J1..J5) that put the TCP at ``p`` with approach ``a``.

    p          TCP position (middle of the jaw pads), mm, base frame
    a          approach direction, e.g. (0, 0, -1) for a top-down grasp (normalised internally)
    j6_deg     expected J6 at that point (the pads move slightly when the gripper opens)
    elbow_up   prefer elbow-up solutions (None: no preference)
    q_ref      current pose; among valid solutions the one closest to it is returned
    Raises IKError when no solution is inside the joint limits and collision-free.
    """
    sols = ik_all(p, a, j6_deg, q4_prev)
    ref = np.zeros(5) if q_ref is None else np.asarray(q_ref, float)
    good = [(q, up) for q, up in sols if in_limits(q)] if check_limits else sols
    if not good:
        q = min(sols, key=lambda s: np.abs(s[0] - ref).sum())[0]
        bad = [i + 1 for i in range(5) if not (LIMITS[i, 0] - 1e-6 <= q[i] <= LIMITS[i, 1] + 1e-6)]
        raise IKError(f"joint limit exceeded on J{bad}: {np.round(q, 1).tolist()}")
    if check_collision:
        safe = [s for s in good if collision(s[0], j6_deg) is None]
        if not safe:
            raise IKError(collision(good[0][0], j6_deg))
        good = safe
    pref = ([s for s in good if s[1] == elbow_up] or good) if elbow_up is not None else good
    return min(pref, key=lambda s: np.abs(s[0] - ref).sum())[0]


# ---------------------------------------------------------------- servo mapping
def joint_to_servo_deg(q_deg, j6_deg: float = 10.0) -> np.ndarray:
    """5 joint angles + J6 -> 6 servo commands (deg, 0..180)."""
    q = np.concatenate([np.asarray(q_deg, float)[:5], [j6_deg]])
    s = 90.0 + DIR * SCALE * q + TRIM
    if np.any(s < 0) or np.any(s > 180):
        raise IKError(f"servo command outside 0..180: {np.round(s, 1).tolist()}")
    return s


def servo_to_joint_deg(s_deg) -> tuple:
    """Inverse of joint_to_servo_deg: 6 servo commands -> (q J1..J5, J6)."""
    q = (np.asarray(s_deg, float) - 90.0 - TRIM) / (DIR * SCALE)
    return q[:5], float(q[5])


def servo_deg_to_us(s_deg) -> np.ndarray:
    return PULSE_MIN_US + (np.asarray(s_deg, float) / 180.0) * (PULSE_MAX_US - PULSE_MIN_US)


# ---------------------------------------------------------------- trajectories
def plan_line(p0, p1, a, j6_deg: float = 10.0, speed_mm_s: float = 40.0, max_joint_deg_s: float = 60.0,
              dt: float = 0.02, q_start=None) -> list:
    """Straight-line TCP motion from p0 to p1 with a constant approach direction.

    Returns one joint vector every ``dt`` seconds; extra steps are inserted so that no joint
    exceeds ``max_joint_deg_s``.
    """
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    n = max(1, int(math.ceil(np.linalg.norm(p1 - p0) / (speed_mm_s * dt))))
    qs = []
    q4 = 0.0 if q_start is None else q_start[3]
    for i in range(n + 1):
        q = ik(p0 + (p1 - p0) * i / n, a, j6_deg, q4_prev=q4, q_ref=qs[-1] if qs else q_start)
        q4 = q[3]
        qs.append(q)
    out = [qs[0]]
    for q in qs[1:]:
        k = max(1, int(math.ceil(np.abs(q - out[-1]).max() / (max_joint_deg_s * dt))))
        for j in range(1, k + 1):
            out.append(out[-1] + (q - out[-1]) * (1.0 / (k - j + 1)))
    return out


load_calibration()

if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True)
    p, a, _ = fk([0, 0, 0, 0, 0])
    print("Zero pose: TCP =", p, " approach =", a)
    for name, tgt, d in [("Top-down grasp, 200 mm ahead", (200, 0, 40), (0, 0, -1)),
                         ("Horizontal reach at 150 mm height", (250, 30, 150), (1, 0, 0)),
                         ("Left side, 45 deg down", (60, 180, 80), (0, 0.7, -0.7))]:
        q = ik(tgt, d)
        p2, _, _ = fk(q)
        print(f"{name}: q = {q}  servo = {joint_to_servo_deg(q)}  error = {np.linalg.norm(p2 - tgt):.1e} mm")
