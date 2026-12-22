"""Teach the drop points (above the baskets) and the camera wait pose on the real robot.

1. Jog the arm with the digital twin (Wi-Fi, or the robot's other Type-C socket) until the closed
   gripper is centred above the basket, pointing straight down, a few cm above the rim.
2. python teach.py drop A --port COM5      (stores the current tool position as drop point A)
   python teach.py wait --port COM5        (stores the current position as the camera wait pose)
   python teach.py list                    (shows what is taught)

Points are stored in calib/points.json and used by sorter.py. The names must match the values
of config.SORT_RULES and config.DEFAULT_DROP.
"""
from __future__ import annotations

import argparse
import sys

import numpy as np

import config as C
import workcell as W


def main(argv=None) -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["drop", "wait", "list", "forget"])
    ap.add_argument("name", nargs="?", help="drop point name, e.g. A, B, REJECT")
    ap.add_argument("--port", help="robot COM port, e.g. COM5")
    args = ap.parse_args(argv)

    points = W.load_points()
    if args.what == "list":
        needed = sorted(set(C.SORT_RULES.values()) | {C.DEFAULT_DROP})
        for n in needed:
            p = points["drop"].get(n)
            print(f"drop {n:8s} " + (f"{p}" if p else "NOT TAUGHT"))
        print(f"wait     {points['wait']}")
        return 0
    if args.what == "forget":
        points["drop"].pop(args.name, None)
        W.save_points(points)
        print(f"drop point {args.name} removed")
        return 0
    if args.what == "drop" and not args.name:
        ap.error("give the drop point name, e.g. teach.py drop A")
    if not args.port:
        ap.error("--port is required to read the robot position")

    from robot_link import RobotLink
    with RobotLink(args.port) as robot:
        tcp = [round(float(v), 1) for v in robot.tcp()]
        approach = robot.status.get("approach", [0, 0, -1])
    if np.dot(approach, [0, 0, -1]) < 0.97:
        print("warning: the gripper is not pointing straight down; the sorter drops top-down")
    if W.top_down_ik(tcp, C.GAP_MAX_MM) is None:
        print(f"refused: {tcp} cannot be reached top-down with the gripper open. Move higher or closer.")
        return 1
    if args.what == "drop":
        points["drop"][args.name] = tcp
        print(f"drop point {args.name} = {tcp}")
    else:
        points["wait"] = tcp
        print(f"wait pose = {tcp}")
    W.save_points(points)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
