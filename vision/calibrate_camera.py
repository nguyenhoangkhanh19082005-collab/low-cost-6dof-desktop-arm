"""Camera -> robot base frame calibration on the table plane.

Uses the A4 sheet of kinematics/calibrate.py (python calibrate.py sheet): its crosses T01..T10
have known positions in the robot base frame once the sheet's notch sits against the base.
The robot does not move, so the servo error (~6 mm) does not enter the camera calibration.

    python calibrate_camera.py                  live picture, click T01..T10 in order
    python calibrate_camera.py --image f.png    same, on a saved picture
    python calibrate_camera.py --pixels p.csv   pixel positions read in HDevelop: id,row,column

Writes calib/image_to_base.json and prints the residual of every cross. Redo it whenever the
camera, its focus or zoom, or the robot base moves.
"""
from __future__ import annotations

import argparse
import csv
import sys

import config as C
import workcell as W


def read_pixel_csv(path) -> dict:
    with open(path, encoding="utf-8") as f:
        return {r["id"].strip(): (float(r["row"]), float(r["column"]))
                for r in csv.DictReader(f)}


def fit_and_report(pixels: dict, targets) -> tuple:
    """pixels: id -> (row, column). Returns (H, residuals) and prints a table."""
    used = [(tid, x, y) for tid, x, y in targets if tid in pixels]
    if len(used) < 6:
        raise SystemExit(f"need at least 6 crosses, got {len(used)}")
    img = [(pixels[t][1], pixels[t][0]) for t, _x, _y in used]     # (column, row)
    wld = [(x, y) for _t, x, y in used]
    H = W.fit_homography(img, wld)
    res = W.homography_residuals(H, img, wld)
    print(f"{'cross':6s} {'x mm':>7s} {'y mm':>7s} {'error mm':>9s}")
    for (tid, x, y), e in zip(used, res):
        print(f"{tid:6s} {x:7.1f} {y:7.1f} {e:9.2f}" + ("   <- check this click" if e > 2.0 else ""))
    mid = W.apply_homography(__import__("numpy").linalg.inv(H), [(180.0, 0.0)])[0]
    print(f"mean {res.mean():.2f} mm, max {res.max():.2f} mm; "
          f"scale {W.mm_per_pixel(H, mid):.3f} mm/pixel at (180, 0)")
    if res.max() > 2.0:
        print("residual above 2 mm: re-click, or calibrate the lens distortion first (README)")
    return H, res


def main(argv=None) -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image", help="use a saved picture instead of the camera")
    ap.add_argument("--pixels", help="CSV with id,row,column of every cross (no clicking)")
    ap.add_argument("--save-image", help="also store the picture used, e.g. calib/sheet.png")
    args = ap.parse_args(argv)

    targets = W.sheet_targets()
    if args.pixels:
        pixels = read_pixel_csv(args.pixels)
    else:
        import vision_halcon as V
        V.require_halcon()
        if args.image:
            img = V.load_image(args.image)
        else:
            cam = V.Camera()
            img = cam.grab()
            cam.close()
        if args.save_image:
            V.ha.write_image(img, "png", 0, args.save_image)
        view = V.Viewer(img)
        pixels = {}
        for tid, x, y in targets:
            view.show(img, text=f"Bấm vào tâm dấu {tid}  (x {x:.0f}, y {y:.0f} mm)")
            pixels[tid] = view.click()
            print(f"{tid}: row {pixels[tid][0]:.1f}, column {pixels[tid][1]:.1f}")
        view.close()

    H, res = fit_and_report(pixels, targets)
    W.save_homography(H, res)
    print(f"saved {C.HOMOGRAPHY_FILE}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
