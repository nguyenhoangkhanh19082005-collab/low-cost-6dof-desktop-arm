"""Bridge between the CAD assembly (wrist_6dof/) and the kinematic model.

Loads every part of the assembled arm, expresses it in the robot base frame used by
``kinematics.py`` and assigns each part to the link that carries it.

Base frame: origin at the J1 axis on the table (bottom face of the Base part),
x forward, y left, z up, millimetres.
"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CAD_DIR = os.path.join(HERE, "..", "wrist_6dof")
if CAD_DIR not in sys.path:
    sys.path.insert(0, CAD_DIR)
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import kinematics as K  # noqa: E402

# Parts of the original 4-axis arm by Mad Scientist. Their geometry is not redistributed, so every
# mesh that goes into the repository uses the simplified stand-ins from stand_in().
ORIGINAL_PARTS = ("Base", "Waist", "Arm01", "Arm02")
ORIGINAL_STL_DIR = os.path.join(HERE, "..", "Robotic arm stl files")

LINK_NAMES = ["base_link", "link1_waist", "link2_upper_arm", "link3_forearm", "link4_wrist", "link5_gripper"]


def originals_available() -> bool:
    """True when the original author's STL files are on this machine (see docs/ORIGINAL_FILES.md)."""
    return os.path.isdir(ORIGINAL_STL_DIR)


def stand_in(tris: np.ndarray, slices: int = 6) -> np.ndarray:
    """Coarse envelope of a part: convex hulls of slabs cut along its longest direction.

    Shows size and position only. Pockets, screw holes and wall thickness are lost.
    """
    from scipy.spatial import ConvexHull
    tris = np.asarray(tris, float).reshape(-1, 3, 3)
    pts = tris.reshape(-1, 3)
    centre = pts.mean(0)
    axis = np.linalg.svd(pts - centre, full_matrices=False)[2][0]
    a = np.concatenate([tris[:, i] for i in (0, 1, 2)])
    b = np.concatenate([tris[:, i] for i in (1, 2, 0)])
    ha, hb, hp = (a - centre) @ axis, (b - centre) @ axis, (pts - centre) @ axis
    cuts = np.linspace(hp.min(), hp.max(), slices + 1)

    def crossing(h):
        m = (ha - h) * (hb - h) < 0
        t = ((h - ha[m]) / (hb[m] - ha[m]))[:, None]
        return a[m] + t * (b[m] - a[m])

    out = []
    for lo, hi in zip(cuts[:-1], cuts[1:]):
        p = np.concatenate([pts[(hp >= lo) & (hp <= hi)], crossing(lo), crossing(hi)])
        p = np.unique(np.round(p, 1), axis=0)
        hull = ConvexHull(p)
        t = p[hull.simplices]
        flip = np.einsum("ij,ij->i", np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), hull.equations[:, :3]) < 0
        t[flip] = t[flip][:, ::-1]
        out.append(t)
    return np.concatenate(out)


def link_of(name: str) -> int:
    """Index of the link (0 = fixed base ... 5 = gripper) that carries a CAD part."""
    if name in ("Board", "Base", "servo_J1") or name.startswith(("wood", "s_J1_", "wt_J1_")):
        return 0
    if name in ("Waist", "horn_J1", "cscrew_J1", "servo_J2", "cover_J2") or name.startswith(
            ("s_hJ1_", "w_J1_", "s_J2_", "wt_J2_")):
        return 1
    if name in ("Arm01", "horn_J2", "cscrew_J2", "horn_J3", "cscrew_J3") or name.startswith(
            ("s_hJ2_", "w_J2_", "s_hJ3_", "w_J3_")):
        return 2
    if name in ("Arm02", "servo_J3", "cover_J3", "servo_J4") or name.startswith(("s_J3_", "wt_J3_", "s_J4_")):
        return 3
    if name in ("horn_J4", "cscrew_J4", "W1_partA", "servo_J5", "s_pivot", "w_pivot") or name.startswith(
            ("s_hJ4_", "s_J5_", "wt2_J5_")):
        return 4
    return 5


@dataclass
class CadModel:
    parts: dict                      # name -> dict(t=(n,3,3) triangles in CAD world frame, col, kind, d)
    B: np.ndarray                    # 3x3 rotation CAD world -> base
    O: np.ndarray                    # base origin expressed in CAD world
    groups: dict = field(default_factory=dict)

    @property
    def world_to_base(self) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = self.B
        T[:3, 3] = -self.B @ self.O
        return T

    @property
    def base_to_world(self) -> np.ndarray:
        return np.linalg.inv(self.world_to_base)

    def to_base(self, x) -> np.ndarray:
        return (np.asarray(x) - self.O) @ self.B.T

    def vertices_base(self, name: str) -> np.ndarray:
        return self.to_base(self.parts[name]["t"].reshape(-1, 3))

    def publishable(self) -> "CadModel":
        """Copy of the model in which the original author's parts are replaced by stand-ins."""
        parts = {n: ({**p, "t": stand_in(p["t"])} if n in ORIGINAL_PARTS else p) for n, p in self.parts.items()}
        return CadModel(parts, self.B, self.O, self.groups)

    def pose_mats(self, q_deg) -> dict:
        """CAD-world 4x4 transform of every part for joint angles q (deg)."""
        Ts = [np.eye(4)] + K.joint_frames(q_deg)
        Bw, Bi = self.world_to_base, self.base_to_world
        return {n: Bi @ Ts[g] @ Bw for n, g in self.groups.items() if g >= 0}


def load() -> CadModel:
    import manual_geometry as G
    P = G.build()
    B = np.stack([G.FWJ, -G.NSJ, G.UPW])
    zb = (P["Base"]["t"].reshape(-1, 3) @ G.UPW).min()
    O = G.WAIST_HUB + (zb - G.WAIST_HUB @ G.UPW) * G.UPW
    return CadModel(P, B, O, {n: link_of(n) for n in P})
