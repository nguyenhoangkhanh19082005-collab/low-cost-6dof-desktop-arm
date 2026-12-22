"""Geometry, grasp planning and robot link of the vision package (no camera or HALCON needed)."""
import json
import math
import queue
import threading

import numpy as np
import pytest

import config as C
import workcell as W
from robot_link import RobotLink, RobotError

import kinematics as K

# A plausible camera: 0.25 mm/pixel, image rows pointing towards the robot, mild perspective.
H_TRUE = np.array([[0.0, -0.25, 300.0],
                   [-0.25, 0.0, 160.0],
                   [0.0, 2e-5, 1.0]])


def world_to_image(pts):
    return W.apply_homography(np.linalg.inv(H_TRUE), pts)


def demo_points(**drops):
    return {"drop": drops or {"A": [58.0, 160.0, 90.0], "B": [146.0, -122.0, 90.0],
                              "REJECT": [153.0, 129.0, 90.0]},
            "wait": list(C.WAIT_TCP)}


# ---------------------------------------------------------------- calibration
def test_homography_recovers_sheet_crosses():
    targets = W.sheet_targets()
    assert len(targets) == 10
    wld = [(x, y) for _t, x, y in targets]
    rng = np.random.default_rng(1)
    img = world_to_image(wld) + rng.normal(0, 0.5, (len(wld), 2))    # half-pixel click noise
    H = W.fit_homography(img, wld)
    assert W.homography_residuals(H, img, wld).max() < 0.5
    # the whole pick zone, not only the crosses, maps within 0.5 mm
    grid = [(x, y) for x in np.linspace(*C.PICK_ZONE_X, 7) for y in np.linspace(*C.PICK_ZONE_Y, 7)]
    err = np.linalg.norm(W.apply_homography(H, world_to_image(grid)) - grid, axis=1)
    assert err.max() < 0.5


def test_homography_needs_four_points():
    with pytest.raises(ValueError):
        W.fit_homography([(0, 0), (1, 0), (0, 1)], [(0, 0), (1, 0), (0, 1)])


def test_parallax_pulls_tops_towards_camera():
    cam = (180.0, 0.0, 450.0)
    top = (180.0 + 100 * 450 / 430, 0.0)    # where a 20 mm tall top at x=280 appears on the table
    p = W.correct_parallax(top, 20.0, cam)
    assert p == pytest.approx([280.0, 0.0], abs=1e-9)
    assert W.correct_parallax((180.0, 0.0), 30.0, cam) == pytest.approx([180.0, 0.0])


def test_blob_to_table_size_and_angle():
    # a 40 x 16 mm part centred at (170, 30) with its long side 30 deg from the robot x axis
    c, a = np.array([170.0, 30.0]), math.radians(30)
    u, v = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    corners = [c + 20 * u + 8 * v, c - 20 * u + 8 * v, c - 20 * u - 8 * v, c + 20 * u - 8 * v]
    px = world_to_image(corners)
    centre = world_to_image([c])[0]
    long_px = (px[0] + px[3]) / 2 - (px[1] + px[2]) / 2       # (d_col, d_row)
    short_px = (px[0] + px[1]) / 2 - (px[2] + px[3]) / 2
    phi = math.atan2(-long_px[1], long_px[0])                 # HALCON: counter-clockwise, row down
    x, y, ang, length, width = W.blob_to_table(H_TRUE, centre[1], centre[0], phi,
                                               np.linalg.norm(long_px) / 2, np.linalg.norm(short_px) / 2)
    assert (x, y) == pytest.approx((170.0, 30.0), abs=0.3)
    assert ang == pytest.approx(30.0, abs=1.0)
    assert length == pytest.approx(40.0, abs=0.6)
    assert width == pytest.approx(16.0, abs=0.6)


def test_color_classifier():
    refs = {"red": [200, 40, 40], "blue": [40, 60, 190], "white": [220, 220, 220]}
    assert W.classify_color([120, 25, 25], refs) == "red"          # same colour, darker
    assert W.classify_color([50, 70, 210], refs) == "blue"
    assert W.classify_color([180, 182, 178], refs) == "white"
    assert W.classify_color([40, 200, 40], refs) == "unknown"
    assert W.classify_color([1, 2, 3], {}) == "unknown"


# ---------------------------------------------------------------- grasp planning
def obj(x=170.0, y=0.0, angle=0.0, length=40.0, width=16.0, label="red", **kw):
    return W.DetectedObject(x=x, y=y, angle_deg=angle, length_mm=length, width_mm=width, label=label, **kw)


def test_pick_zone_is_reachable_everywhere():
    for x in np.linspace(*C.PICK_ZONE_X, 7):
        for y in np.linspace(*C.PICK_ZONE_Y, 7):
            p = W.plan_pick(obj(x, y, angle=math.degrees(math.atan2(y, x)) + 90), demo_points())
            assert p.ok, (x, y, p.reason)


def test_jaw_axis_matches_the_gripper():
    # jaws close along the J1 heading: check against the gripper frame from forward kinematics
    for p in ([160, 0, 30], [150, 80, 30], [130, -70, 25], [230, 60, 30]):
        q = W.top_down_ik(p, 30)
        _tcp, _a, R = K.fk(q, K.gripper_j6_for_gap(30))
        closing = [c for c in R.T if abs(c[2]) < 1e-6 and abs(abs(np.dot(c[:2], [np.cos(np.radians(q[0])), np.sin(np.radians(q[0]))])) - 1) < 1e-6]
        assert closing, f"no horizontal gripper axis along the J1 heading at {p}"


def test_plan_checks_width_along_the_jaws():
    pts = demo_points()
    # long side radial (along the jaws): 40 mm does not fit
    p = W.plan_pick(obj(170, 0, angle=0, length=40, width=16), pts)
    assert not p.ok and "wide along the jaws" in p.reason
    # same part turned 90 deg: the 16 mm side is between the jaws
    p = W.plan_pick(obj(170, 0, angle=90, length=40, width=16), pts)
    w = obj(170, 0, angle=90, length=40, width=16).extent_along(p.jaw_axis_deg)
    assert p.ok and 16 <= w < 20
    assert p.gap_open == pytest.approx(w + C.OPEN_MARGIN_MM) and p.gap_close == pytest.approx(w - C.SQUEEZE_MM)


def test_plan_command_sequence():
    p = W.plan_pick(obj(180, 40, angle=90, height_mm=24.0), demo_points())
    assert p.ok and p.drop == "A"
    names = [c["cmd"] for c in p.commands]
    assert names == ["gripper", "move_pose", "move_linear", "gripper", "move_linear",
                     "move_pose", "gripper", "move_pose"]
    assert p.commands[1]["p"][2] >= C.SAFE_Z
    # pads touch the part at the grasp height (24/2 < 17 -> 17 mm), with the jaws at the part width
    q = W.top_down_ik(p.commands[2]["p"], p.gap_open)
    assert q is not None
    contact = K.fk(q, K.gripper_j6_for_gap(p.gap_open - C.OPEN_MARGIN_MM))[0]
    assert contact[2] == pytest.approx(C.MIN_TCP_Z_MM, abs=0.2)
    assert contact[:2] == pytest.approx([180, 40], abs=0.2)
    # the open pads start higher than the contact point: the crank lowers them while closing
    assert p.commands[2]["p"][2] > contact[2] + 1
    # closing to the commanded gap never reaches the table
    assert K.collision(q, K.gripper_j6_for_gap(p.gap_close)) is None


def test_plan_refusals():
    pts = demo_points()
    assert "outside" in W.plan_pick(obj(100, 0, angle=90), pts).reason
    assert "too low" in W.plan_pick(obj(170, 0, angle=90, height_mm=12), pts).reason
    assert "not taught" in W.plan_pick(obj(170, 0, angle=90, label="red"), demo_points(B=[146, -122, 90])).reason
    assert W.plan_pick(obj(170, 0, angle=90, label="unknown"), pts).drop == "REJECT"
    assert W.plan_pick(obj(170, 0, angle=90, defect=True), pts).drop == "REJECT"


def test_travel_height_follows_highest_drop():
    pts = demo_points(A=[58, 160, 120], B=[146, -122, 90], REJECT=[153, 129, 90])
    p = W.plan_pick(obj(170, 0, angle=90), pts)
    assert p.ok and p.commands[1]["p"][2] == pytest.approx(120.0)


def test_wait_pose_leaves_pick_zone_clear():
    q = W.top_down_ik(C.WAIT_TCP, C.GAP_MAX_MM)
    assert q is not None
    pts = K.body_points(q)
    inside = ((pts[:, 0] > C.PICK_ZONE_X[0] - 10) & (pts[:, 0] < C.PICK_ZONE_X[1] + 10)
              & (np.abs(pts[:, 1]) < C.PICK_ZONE_Y[1] + 10))
    assert not inside.any()


def test_points_file_roundtrip(tmp_path):
    f = tmp_path / "points.json"
    assert W.load_points(str(f))["drop"] == {}
    W.save_points(demo_points(), str(f))
    assert W.load_points(str(f))["drop"]["A"] == [58.0, 160.0, 90.0]


# ---------------------------------------------------------------- robot link
class FakeSerial:
    """Answers like the firmware: a reply per command, then status lines."""

    def __init__(self, refuse=()):
        self.lines = queue.Queue()
        self.sent = []
        self.refuse = set(refuse)
        self.closed = False

    def write(self, data):
        msg = json.loads(data.decode())
        self.sent.append(msg)
        if "id" in msg:
            ok = msg["cmd"] not in self.refuse
            self.lines.put({"t": "reply", "cmd": msg["cmd"], "id": msg["id"], "ok": ok,
                            "err": "" if ok else "target out of reach"})
        threading.Timer(0.05, lambda: self.lines.put(
            {"t": "status", "mode": "idle", "queue": False, "tcp": [111, 12.5, 40]})).start()

    def readline(self):
        try:
            return (json.dumps(self.lines.get(timeout=0.1)) + "\n").encode()
        except queue.Empty:
            return b""

    def close(self):
        self.closed = True


def test_robot_link_commands_and_idle():
    fake = FakeSerial(refuse={"move_pose"})
    with RobotLink(serial_obj=fake, timeout_s=1.0) as r:
        assert fake.sent[0] == {"cmd": "serial_status", "on": True}
        assert r.send({"cmd": "gripper", "gap": 20})["ok"]
        with pytest.raises(RobotError, match="out of reach"):
            r.send({"cmd": "move_pose", "p": [0, 0, 0]})
        assert r.wait_idle(timeout_s=2.0)["mode"] == "idle"
        assert r.tcp() == (111, 12.5, 40)
    assert fake.closed
