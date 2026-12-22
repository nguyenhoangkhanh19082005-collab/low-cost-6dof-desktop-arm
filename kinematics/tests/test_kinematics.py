"""Automated checks for kinematics.py and the exported URDF.

Run from the kinematics/ folder:  python -m pytest -q
The tests marked ``cad`` rebuild the CAD assembly (about 30 s).
"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import kinematics as K  # noqa: E402

URDF = os.path.join(ROOT, "..", "ros2_ws", "src", "robot6dof_description", "urdf", "robot6dof.urdf")
MESHES = os.path.join(os.path.dirname(URDF), "..", "meshes")


def random_q(rng, n):
    return rng.uniform(K.LIMITS[:, 0], K.LIMITS[:, 1], size=(n, 5))


# ---------------------------------------------------------------- solver
def test_fk_ik_roundtrip():
    rng = np.random.default_rng(0)
    for q in random_q(rng, 2000):
        j6 = rng.uniform(K.J6_CLOSE_MIN, K.J6_OPEN_MAX)
        p, a, _ = K.fk(q, j6)
        q2 = K.ik(p, a, j6, q_ref=q, elbow_up=None, check_collision=False)
        p2, a2, _ = K.fk(q2, j6)
        assert np.linalg.norm(p2 - p) < 1e-6
        assert math.degrees(math.acos(min(1.0, a2 @ a))) < 1e-4


def test_ik_returns_requested_solution_branch():
    rng = np.random.default_rng(1)
    for q in random_q(rng, 300):
        p, a, _ = K.fk(q)
        q2 = K.ik(p, a, q_ref=q, elbow_up=None, check_collision=False)
        assert np.abs(q2 - q).max() < 1e-6          # closest solution to the reference is the original


def test_unreachable_point_raises():
    with pytest.raises(K.IKError):
        K.ik((600, 0, 100), (1, 0, 0))
    with pytest.raises(K.IKError):
        K.ik((20, 0, 30), (0, 0, -1))              # inside the base


def test_collision_rejects_table_contact():
    with pytest.raises(K.IKError):
        K.ik((200, 0, 2), (0, 0, -1))              # fingertips would go below the table


def test_servo_mapping_and_gripper_inverse():
    q = np.array([10.0, -20.0, 30.0, -40.0, 50.0])
    s = K.joint_to_servo_deg(q, 5.0)
    assert np.allclose(s, 90 + K.DIR * np.r_[q, 5.0] + K.TRIM)
    assert np.allclose(K.servo_deg_to_us([0, 90, 180]), [K.PULSE_MIN_US, 1500, K.PULSE_MAX_US])
    for gap in (5, 12, 24, 33):
        assert abs(K.gripper_gap(K.gripper_j6_for_gap(gap)) - gap) < 1e-9


# ---------------------------------------------------------------- URDF (independent parser)
@pytest.fixture(scope="module")
def urdf():
    yourdfpy = pytest.importorskip("yourdfpy")
    return yourdfpy.URDF.load(URDF, build_scene_graph=True, load_meshes=False)


def test_urdf_fk_matches_python(urdf):
    rng = np.random.default_rng(2)
    for q in random_q(rng, 500):
        urdf.update_cfg(np.radians(q))
        T = urdf.get_transform("tcp_link", "base_link")
        p, a, _ = K.fk(q, 10.0)
        assert np.linalg.norm(T[:3, 3] * 1000 - p) < 1e-6
        assert np.linalg.norm(T[:3, :3] @ K.AX_J4 - a) < 1e-9


def read_stl(path):
    with open(path, "rb") as f:
        f.seek(80)
        n = np.frombuffer(f.read(4), "<u4")[0]
        rec = np.frombuffer(f.read(), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")], count=n)
    return rec["v"].reshape(-1, 3).astype(float)


@pytest.mark.cad
def test_urdf_meshes_follow_cad_assembly(urdf):
    """Each URDF link mesh, posed by the URDF, lands exactly on the CAD parts posed by kinematics.py."""
    import cad_bridge
    if not cad_bridge.originals_available():
        pytest.skip("needs the original author's STL files, see docs/ORIGINAL_FILES.md")
    cad = cad_bridge.load().publishable()
    rng = np.random.default_rng(3)
    for q in random_q(rng, 10):
        urdf.update_cfg(np.radians(q))
        M = cad.pose_mats(q)
        for i, link in enumerate(cad_bridge.LINK_NAMES):
            v_link = read_stl(os.path.join(MESHES, f"{link}.stl"))
            T = urdf.get_transform(link, "base_link")
            v_urdf = (v_link @ T[:3, :3].T + T[:3, 3]) * 1000
            parts = [n for n, g in cad.groups.items() if g == i]
            v_cad = np.concatenate([cad.to_base((M[n][:3, :3] @ cad.parts[n]["t"].reshape(-1, 3).T).T
                                                + M[n][:3, 3]) for n in parts])
            assert np.abs(v_urdf - v_cad).max() < 0.01      # mm (float32 rounding)
