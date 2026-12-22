"""Geometry between the camera, the table and the robot, and grasp planning.

No HALCON here: this module is plain numpy so it can be tested without a camera or licence.

  * fit_homography / apply_homography: image pixels -> table plane in the robot base frame,
    fitted from the crosses of the kinematics/calibrate.py A4 sheet (no robot motion needed,
    so the servo error does not enter the camera calibration).
  * correct_parallax: top of a tall object -> point straight below it on the table.
  * plan_pick: checks reach, jaw direction and opening, and builds the robot command list.

The jaw direction matters: this arm positions the tool with 5 joints (3 for position, 2 for the
approach direction). With a top-down approach nothing is left to turn the gripper about the
vertical, so the jaws always close along the J1 heading (the arm's vertical plane). An object
is graspable only if its width measured along that direction fits between the jaws.
"""
from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "kinematics"))

import kinematics as K  # noqa: E402

import config as C  # noqa: E402

DOWN = np.array([0.0, 0.0, -1.0])


# ---------------------------------------------------------------- calibration sheet
def sheet_targets() -> list:
    """(id, x, y) of the crosses on the printed calibration sheet, in the robot base frame (mm)."""
    import calibrate  # kinematics/calibrate.py: same deterministic plan as the printed sheet
    return [(tid, float(p[0]), float(p[1])) for tid, p, _a in calibrate.plan_targets()]


# ---------------------------------------------------------------- image -> table plane
def fit_homography(img_pts, world_pts) -> np.ndarray:
    """3x3 projective transform from image (column, row) to table (x, y), least squares (DLT).

    Needs >= 4 points, not on one line. Points are normalised first for numerical stability.
    """
    img = np.asarray(img_pts, float)
    wld = np.asarray(world_pts, float)
    if len(img) < 4 or len(img) != len(wld):
        raise ValueError("need at least 4 matching point pairs")

    def normaliser(p):
        c = p.mean(axis=0)
        s = math.sqrt(2) / np.mean(np.linalg.norm(p - c, axis=1))
        return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])

    Ti, Tw = normaliser(img), normaliser(wld)
    a = (Ti @ np.c_[img, np.ones(len(img))].T).T
    b = (Tw @ np.c_[wld, np.ones(len(wld))].T).T
    rows = []
    for (u, v, _), (x, y, _) in zip(a, b):
        rows.append([-u, -v, -1, 0, 0, 0, u * x, v * x, x])
        rows.append([0, 0, 0, -u, -v, -1, u * y, v * y, y])
    _, _, vt = np.linalg.svd(np.asarray(rows))
    Hn = vt[-1].reshape(3, 3)
    H = np.linalg.inv(Tw) @ Hn @ Ti
    return H / H[2, 2]


def apply_homography(H, pts) -> np.ndarray:
    p = np.atleast_2d(np.asarray(pts, float))
    q = (H @ np.c_[p, np.ones(len(p))].T).T
    return q[:, :2] / q[:, 2:3]


def homography_residuals(H, img_pts, world_pts) -> np.ndarray:
    """Distance (mm) between mapped image points and their known table positions."""
    return np.linalg.norm(apply_homography(H, img_pts) - np.asarray(world_pts, float), axis=1)


def mm_per_pixel(H, at_px) -> float:
    """Local scale of the image at a pixel (mean of the two axes), for size measurements."""
    p0 = apply_homography(H, [at_px])[0]
    px = apply_homography(H, [(at_px[0] + 1, at_px[1])])[0]
    py = apply_homography(H, [(at_px[0], at_px[1] + 1)])[0]
    return float((np.linalg.norm(px - p0) + np.linalg.norm(py - p0)) / 2)


def save_homography(H, residuals, path=C.HOMOGRAPHY_FILE) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"image_to_base": np.asarray(H).tolist(),
                   "residual_mm": {"mean": float(np.mean(residuals)), "max": float(np.max(residuals))}}, f, indent=2)


def load_homography(path=C.HOMOGRAPHY_FILE) -> np.ndarray:
    with open(path, encoding="utf-8") as f:
        return np.asarray(json.load(f)["image_to_base"], float)


def correct_parallax(p_table, height_mm, camera=C.CAMERA_POSITION_MM) -> np.ndarray:
    """The homography maps onto the table (z = 0). The top face of an object h mm tall is seen
    along the camera ray, so it maps too far from the point below the camera. Pull it back."""
    cx, cy, cz = camera
    if height_mm >= cz:
        raise ValueError("object taller than the camera height")
    k = (cz - height_mm) / cz
    p = np.asarray(p_table, float)
    return np.array([cx + (p[0] - cx) * k, cy + (p[1] - cy) * k])


def blob_to_table(H, row, col, phi, len1, len2):
    """HALCON smallest_rectangle2 result (pixels) -> centre (x, y), angle (deg) and side lengths
    (mm) on the table, in the robot base frame.

    HALCON images use (row, column) with row pointing down; phi is counter-clockwise from the
    column axis as seen on screen, so the long side points along (d_col, d_row) = (cos phi, -sin phi).
    Mapping both sides through the homography handles perspective and the flipped axes.
    """
    c = apply_homography(H, [(col, row)])[0]
    d_long = np.array([math.cos(phi), -math.sin(phi)])
    d_short = np.array([math.sin(phi), math.cos(phi)])
    ends = apply_homography(H, [(col + d_long[0] * len1, row + d_long[1] * len1),
                                (col - d_long[0] * len1, row - d_long[1] * len1),
                                (col + d_short[0] * len2, row + d_short[1] * len2),
                                (col - d_short[0] * len2, row - d_short[1] * len2)])
    long_vec = ends[0] - ends[1]
    length = float(np.linalg.norm(long_vec))
    width = float(np.linalg.norm(ends[2] - ends[3]))
    angle = math.degrees(math.atan2(long_vec[1], long_vec[0]))
    angle = (angle + 90.0) % 180.0 - 90.0          # a rectangle looks the same turned by 180 deg
    return float(c[0]), float(c[1]), angle, length, width


def classify_color(mean_rgb, references: dict, max_distance=60.0) -> str:
    """Nearest taught colour (references: name -> [r, g, b], 0-255), or "unknown" if none is close.

    Colours are compared after removing brightness (chromaticity), so a shadow or a slightly
    different exposure does not change the class; the brightness still counts a little so that
    white, grey and black parts stay apart.
    """
    def feat(rgb):
        v = np.asarray(rgb, float)
        s = v.sum() + 1e-6
        return np.r_[v / s * 255.0 * 3, s / 3 * 0.35]

    if not references:
        return "unknown"
    f = feat(mean_rgb)
    name, dist = min(((n, float(np.linalg.norm(f - feat(ref)))) for n, ref in references.items()),
                     key=lambda nd: nd[1])
    return name if dist <= max_distance else "unknown"


# ---------------------------------------------------------------- objects and grasps
@dataclass
class DetectedObject:
    """One part found by the camera, already in the robot base frame."""
    x: float                   # centre (mm)
    y: float
    angle_deg: float           # direction of the long side of the enclosing rectangle
    length_mm: float           # long side
    width_mm: float            # short side
    label: str = "unknown"     # class from the vision step
    defect: bool = False
    height_mm: float = C.DEFAULT_OBJECT_HEIGHT_MM
    extra: dict = field(default_factory=dict)

    def extent_along(self, direction_deg: float) -> float:
        """Size of the object's rectangle measured along a direction (mm)."""
        a = math.radians(direction_deg - self.angle_deg)
        return abs(self.length_mm * math.cos(a)) + abs(self.width_mm * math.sin(a))


@dataclass
class PickPlan:
    ok: bool
    reason: str = ""
    drop: str = ""
    grasp: tuple = ()          # TCP (x, y, z) at the grasp
    jaw_axis_deg: float = 0.0  # direction in which the jaws close
    gap_open: float = 0.0
    gap_close: float = 0.0
    commands: list = field(default_factory=list)


def in_pick_zone(x, y) -> bool:
    return C.PICK_ZONE_X[0] <= x <= C.PICK_ZONE_X[1] and C.PICK_ZONE_Y[0] <= y <= C.PICK_ZONE_Y[1]


def top_down_ik(p, gap_mm):
    """Joint angles for a top-down TCP pose, or None (out of reach, limit or collision)."""
    try:
        return K.ik(np.asarray(p, float), DOWN, K.gripper_j6_for_gap(gap_mm))
    except K.IKError:
        return None


def jaw_axis_deg(q) -> float:
    """Direction (deg, base frame) along which the jaws close for a top-down grasp at joint pose q.
    Equal to the J1 angle: see the module docstring."""
    return float(q[0])


# ---------------------------------------------------------------- taught points
def load_points(path=None) -> dict:
    """Taught positions: {"drop": {name: [x, y, z]}, "wait": [x, y, z]} (empty until taught)."""
    path = path or C.POINTS_FILE
    if not os.path.exists(path):
        return {"drop": {}, "wait": list(C.WAIT_TCP)}
    with open(path, encoding="utf-8") as f:
        pts = json.load(f)
    pts.setdefault("drop", {})
    pts.setdefault("wait", list(C.WAIT_TCP))
    return pts


def save_points(points, path=None) -> None:
    path = path or C.POINTS_FILE
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(points, f, indent=2)


def travel_z(points) -> float:
    """Height for sideways moves: SAFE_Z or the highest taught drop point, whichever is higher."""
    return max([C.SAFE_Z] + [p[2] for p in points["drop"].values()])


def choose_drop(obj: DetectedObject) -> str:
    if obj.defect:
        return C.DEFAULT_DROP
    return C.SORT_RULES.get(obj.label, C.DEFAULT_DROP)


def plan_pick(obj: DetectedObject, points=None) -> PickPlan:
    """Decide whether and how to pick the object, and build the command list for the robot.
    `points`: taught drop / wait positions (load_points()); without a taught drop point for the
    object's class the plan is refused."""
    points = points if points is not None else load_points()
    if not in_pick_zone(obj.x, obj.y):
        return PickPlan(False, "outside the pick zone")
    top = obj.height_mm
    grasp_z = max(top / 2, C.MIN_TCP_Z_MM)
    if grasp_z > top - 3:
        return PickPlan(False, f"object too low to grasp ({top:.0f} mm, needs > {C.MIN_TCP_Z_MM + 3:.0f} mm)")
    above_z = max(top + C.APPROACH_ABOVE_MM, travel_z(points))

    # Jaw direction first: it only depends on where the part is (J1 heading), not on the opening.
    q_probe = top_down_ik((obj.x, obj.y, max(grasp_z, C.SAFE_Z)), C.GAP_MAX_MM)
    if q_probe is None:
        return PickPlan(False, "part out of reach")
    axis = jaw_axis_deg(q_probe)
    width = obj.extent_along(axis)
    if width > C.MAX_OBJECT_WIDTH_MM:
        return PickPlan(False, f"object is {width:.0f} mm wide along the jaws (max {C.MAX_OBJECT_WIDTH_MM:.0f} mm); "
                               "turn it so its narrow side faces the robot", jaw_axis_deg=axis)
    gap_open = min(C.GAP_MAX_MM, width + C.OPEN_MARGIN_MM)
    gap_close = max(C.GAP_MIN_MM, width - C.SQUEEZE_MM)
    j6_open, j6_close = K.gripper_j6_for_gap(gap_open), K.gripper_j6_for_gap(gap_close)

    # The `gripper` command turns only J6. The jaws hang from a crank, so closing them also moves
    # the pads down the tool axis (up to ~18 mm from fully open). Solve the arm so that the pads
    # are at the grasp height when they touch the part (gap = part width), then descend with the
    # same arm pose and the jaws open: the pads start higher and come down onto the part while
    # they close. The commanded gap is a little smaller still, so the servo keeps squeezing.
    q = top_down_ik((obj.x, obj.y, grasp_z), min(C.GAP_MAX_MM, width))
    if q is None:
        return PickPlan(False, "grasp pose out of reach or colliding")
    for j6, what in ((j6_open, "open"), (j6_close, "closed")):
        if K.collision(q, j6):
            return PickPlan(False, f"{what} jaws would hit the table at the grasp pose")
    p_open = K.fk(q, j6_open)[0]
    above_z = max(above_z, p_open[2] + 10.0)
    if top_down_ik((p_open[0], p_open[1], above_z), gap_open) is None:
        return PickPlan(False, "pre-grasp pose out of reach")

    drop_name = choose_drop(obj)
    if drop_name not in points["drop"]:
        return PickPlan(False, f"drop point {drop_name} not taught yet (python teach.py drop {drop_name})",
                        jaw_axis_deg=axis)
    drop = tuple(points["drop"][drop_name])
    if top_down_ik(drop, gap_close) is None:
        return PickPlan(False, f"drop point {drop_name} cannot be reached top-down: teach it again")
    wait = tuple(points["wait"])

    def r(v):
        return [round(float(c), 1) for c in v]

    down = [0, 0, -1]
    above = (p_open[0], p_open[1], above_z)
    o, c = round(j6_open, 2), round(j6_close, 2)
    cmds = [
        {"cmd": "gripper", "gap": round(gap_open, 1)},
        {"cmd": "move_pose", "p": r(above), "a": down, "j6": o},
        {"cmd": "move_linear", "p": r(p_open), "a": down, "j6": o, "speed": C.DESCEND_SPEED_MM_S},
        {"cmd": "gripper", "gap": round(gap_close, 1)},
        {"cmd": "move_linear", "p": r((obj.x, obj.y, above_z)), "a": down, "j6": c, "speed": C.DESCEND_SPEED_MM_S},
        {"cmd": "move_pose", "p": r(drop), "a": down, "j6": c},
        {"cmd": "gripper", "gap": round(gap_open, 1)},
        {"cmd": "move_pose", "p": r(wait), "a": down},
    ]
    return PickPlan(True, "", drop_name, (obj.x, obj.y, grasp_z), axis, gap_open, gap_close, cmds)


def pick_order(objects, points=None) -> list:
    """Graspable objects first, nearest to the robot first (shorter moves, less occlusion)."""
    points = points if points is not None else load_points()
    plans = [(o, plan_pick(o, points)) for o in objects]
    return sorted(plans, key=lambda op: (not op[1].ok, math.hypot(op[0].x, op[0].y)))
