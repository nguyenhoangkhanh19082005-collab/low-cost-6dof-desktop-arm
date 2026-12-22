"""Named poses of the arm: zero (assembly), PARK and READY, with the gravity load on every servo.

PARK is the rest pose: the arm folded low in front of the base, the gripper about 2 cm above
the table. RC servos have no brake and their spur gearboxes are not self-locking, so an
unpowered arm can creep. Folded low, it can only sink until the gripper rests on the table: the
table is the brake. The 18-25 mm clearance absorbs servo error (up to ~30 mm vertically before
calibration) so the parked arm is never commanded into the table.

How PARK was chosen: grid search over J2, J3, J5 (J1 = J4 = 0, every joint within +-75 deg so the
servos stay off their end stops), collision-free, tool centre in front of the base, lowest point
of the arm 18-25 mm above the table; among those, the smallest gravity load on J2 and J3.

Run: python poses.py            -> table in the console + out/tu_the_park_ready.png
     python poses.py --search   -> repeat the PARK search (a few minutes)
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

import kinematics as K
import statics as S

HERE = os.path.dirname(os.path.abspath(__file__))


def named_poses():
    ready = K.ik(K.READY_TCP, K.READY_APPROACH, K.READY_J6)
    return [("Tư thế lắp (0)", np.zeros(5), 10.0),
            ("PARK (nghỉ, gập thấp)", K.PARK_Q, K.PARK_J6),
            ("READY (sẵn sàng)", ready, K.READY_J6)]


CLEARANCE_MM = (18.0, 25.0)


def search_park(step=1.0):
    best = None
    for q2 in np.arange(0, 76, step):
        for q3 in np.arange(0, 76, step):
            for q5 in np.arange(-60, 31, 5.0):
                q = np.array([0, q2, q3, 0, q5], float)
                cost = S.load_ratio(q)[1:3].max()
                if best is not None and cost >= best[0]:
                    continue
                if K.fk(q, 0)[0][0] < 60 or K.collision(q) is not None:
                    continue
                low = K.body_points(q)[:, 2].min()
                if CLEARANCE_MM[0] <= low <= CLEARANCE_MM[1]:
                    best = (cost, q)
    return best[1]


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    print(f"{'Pose':26s} {'J1..J5 (deg)':34s} {'servo J1..J6':36s} {'load % stall (50 g)':s}")
    for name, q, j6 in named_poses():
        s = K.joint_to_servo_deg(q, j6)
        lr = S.load_ratio(q, 50) * 100
        print(f"{name:26s} {str(np.round(q, 1).tolist()):34s} {str(np.round(s, 0).tolist()):36s} "
              f"{str(np.round(lr, 0).tolist())}")

    import cad_bridge
    import manual_render as MR
    from PIL import Image, ImageDraw, ImageFont
    cad = cad_bridge.load()
    scene = MR.Scene(cad.parts, (700, 760))
    import manual_geometry as G
    view = (math.cos(math.radians(22)) * (math.cos(math.radians(-60)) * G.FWJ + math.sin(math.radians(-60)) * G.NSJ)
            + math.sin(math.radians(22)) * G.UPW)
    tiles = []
    f1 = ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 22)
    f2 = ImageFont.truetype("C:/Windows/Fonts/arial.ttf", 17)
    for name, q, j6 in named_poses():
        M = cad.pose_mats(q)
        items = [(n, M[n], "new") for n in cad.parts]
        pts = np.concatenate([(M[n][:3, :3] @ cad.parts[n]["t"].reshape(-1, 3)[::60].T).T + M[n][:3, 3]
                              for n in cad.parts])
        im = scene.render(items, view, pts, size=(700, 760), margin=1.25).convert("RGB")
        d = ImageDraw.Draw(im)
        d.rectangle((0, 0, 700, 44), fill=(29, 78, 137))
        d.text((14, 22), name, font=f1, fill="white", anchor="lm")
        s = K.joint_to_servo_deg(q, j6)
        lr = S.load_ratio(q, 50) * 100
        d.rectangle((0, 690, 700, 760), fill="white")
        d.text((14, 706), "Servo: " + "  ".join(f"J{i + 1} {v:.0f}°" for i, v in enumerate(s)), font=f2,
               fill=(30, 30, 30))
        d.text((14, 732), "Tải trọng lực (vật 50 g): " + "  ".join(f"J{i + 1} {v:.0f}%" for i, v in
                                                                 enumerate(lr[1:], 1)), font=f2, fill=(30, 30, 30))
        tiles.append(im)
    sheet = Image.new("RGB", (2100, 760), "white")
    for i, im in enumerate(tiles):
        sheet.paste(im, (i * 700, 0))
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    sheet.save(os.path.join(HERE, "out", "tu_the_park_ready.png"))
    print("-> out/tu_the_park_ready.png")


if __name__ == "__main__":
    if "--search" in sys.argv:
        print("PARK =", search_park())
    else:
        main()
