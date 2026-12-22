"""Vision sorting: detect parts on the table with HALCON and sort them with the robot.

    python sorter.py focus                       live sharpness score while you set up the camera
    python sorter.py detect [--image f.png]      show detections and pick plans, robot not used
    python sorter.py teach-color red             one red part in the pick zone -> reference colour
    python sorter.py run --port COM5 [--once]    sort until the pick zone is empty
    python sorter.py snapshot calib/sample.png   save one averaged picture

Before `run`: calibrate_camera.py, teach.py drop <name> for every drop point, teach-color.
"""
from __future__ import annotations

import argparse
import sys
import time

import config as C
import workcell as W


def _picture(args, cam=None):
    import vision_halcon as V
    if getattr(args, "image", None):
        return V.load_image(args.image)
    return cam.grab()


def cmd_focus(args) -> int:
    import vision_halcon as V
    cam = V.Camera()
    img = cam.grab(1)
    view = V.Viewer(img)
    H = _try_homography()
    roi = V.pick_zone_region(H) if H is not None else None
    best = 0.0
    print("Move the camera / focus ring; Ctrl+C to stop. Higher is sharper.")
    try:
        while True:
            img = cam.grab(1)
            s = V.sharpness(img, roi)
            best = max(best, s)
            view.show(img, roi=roi, text=f"Độ nét {s:6.1f}   (cao nhất {best:6.1f})")
            print(f"\rsharpness {s:6.1f}  best {best:6.1f}", end="")
            time.sleep(0.2)
    except KeyboardInterrupt:
        print()
    cam.close()
    return 0


def _try_homography():
    try:
        return W.load_homography()
    except FileNotFoundError:
        return None


def _need_homography():
    H = _try_homography()
    if H is None:
        raise SystemExit("camera not calibrated: run calibrate_camera.py first")
    return H


def report(objects, plans) -> None:
    if not objects:
        print("no part in the pick zone")
    for o, p in zip(objects, plans):
        state = f"-> {p.drop}, jaws {p.gap_open:.0f}/{p.gap_close:.0f} mm" if p.ok else f"skip: {p.reason}"
        print(f"{o.label:8s} ({o.x:6.1f}, {o.y:6.1f}) {o.length_mm:4.0f}x{o.width_mm:3.0f} mm "
              f"angle {o.angle_deg:5.0f}  convexity {o.extra.get('convexity', 1):.3f}"
              f"{'  DEFECT' if o.defect else ''}  {state}")


def cmd_detect(args) -> int:
    import vision_halcon as V
    H = _need_homography()
    cam = None if args.image else V.Camera()
    img = _picture(args, cam)
    objects, parts, roi = V.detect(img, H)
    plans = [W.plan_pick(o) for o in objects]
    report(objects, plans)
    view = V.Viewer(img)
    view.show(img, roi, parts, objects, plans, text="Bấm vào ảnh để đóng")
    view.click()
    view.close()
    if cam:
        cam.close()
    return 0


def cmd_teach_color(args) -> int:
    import vision_halcon as V
    H = _need_homography()
    cam = None if args.image else V.Camera()
    img = _picture(args, cam)
    objects, _parts, _roi = V.detect(img, H, colors={})
    if len(objects) != 1:
        raise SystemExit(f"put exactly one part in the pick zone (found {len(objects)})")
    colors = V.load_colors()
    colors[args.name] = objects[0].extra["rgb"]
    V.save_colors(colors)
    print(f"colour {args.name} = RGB {colors[args.name]}")
    if args.name not in C.SORT_RULES:
        print(f"note: add {args.name!r} to config.SORT_RULES, otherwise it goes to {C.DEFAULT_DROP}")
    return 0


def cmd_snapshot(args) -> int:
    import vision_halcon as V
    cam = V.Camera()
    V.ha.write_image(cam.grab(), "png", 0, args.path)
    cam.close()
    print(f"saved {args.path}")
    return 0


def cmd_run(args) -> int:
    import vision_halcon as V
    from robot_link import RobotLink, RobotError
    H = _need_homography()
    points = W.load_points()
    cam = V.Camera()
    sorted_count, empty_rounds = 0, 0
    with RobotLink(args.port) as robot:
        robot.send({"cmd": "move_pose", "p": list(points["wait"]), "a": [0, 0, -1]})
        robot.wait_idle()
        while True:
            img = cam.grab()
            objects, _parts, _roi = V.detect(img, H)
            ranked = W.pick_order(objects, points)
            report([o for o, _ in ranked], [p for _, p in ranked])
            todo = [(o, p) for o, p in ranked if p.ok]
            if not todo:
                empty_rounds += 1
                if args.once or empty_rounds >= 2:
                    break
                time.sleep(1.0)
                continue
            empty_rounds = 0
            obj, plan = todo[0]          # one part per picture: the others may have been bumped
            print(f"picking {obj.label} at ({obj.x:.0f}, {obj.y:.0f}) -> {plan.drop}")
            try:
                robot.run(plan.commands)
                robot.wait_idle()
            except RobotError as e:
                print(f"robot: {e}; stopping")
                robot.send({"cmd": "stop"}, check=False)
                break
            sorted_count += 1
            if args.once:
                break
    cam.close()
    print(f"sorted {sorted_count} part(s)")
    return 0


def main(argv=None) -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("focus")
    d = sub.add_parser("detect")
    d.add_argument("--image")
    t = sub.add_parser("teach-color")
    t.add_argument("name")
    t.add_argument("--image")
    s = sub.add_parser("snapshot")
    s.add_argument("path")
    r = sub.add_parser("run")
    r.add_argument("--port", required=True)
    r.add_argument("--once", action="store_true", help="sort one part and stop")
    args = ap.parse_args(argv)
    return {"focus": cmd_focus, "detect": cmd_detect, "teach-color": cmd_teach_color,
            "snapshot": cmd_snapshot, "run": cmd_run}[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
