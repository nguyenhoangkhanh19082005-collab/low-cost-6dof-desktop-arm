"""Image acquisition and part detection with MVTec HALCON (Python interface: `import halcon`).

Pipeline for parts lying on the black table:

    grab N frames -> average -> (undistort) -> HSV value channel -> threshold inside the pick
    zone -> clean up -> one region per part -> rectangle, colour, convexity -> robot frame

The geometry (pixels -> robot base frame) lives in workcell.py and has no HALCON dependency.

Requires HALCON installed with a valid licence and the matching Python package, for example
HALCON 24.11.1 -> `pip install mvtec-halcon==24111.0.0`. Operator names follow the HALCON
reference manual; HALCON Python returns control outputs as lists, hence the _one() helper.
"""
from __future__ import annotations

import json
import os

import numpy as np

import config as C
import workcell as W

try:
    import halcon as ha
except ImportError:   # tests and planning work without HALCON
    ha = None


def require_halcon():
    if ha is None:
        raise RuntimeError("HALCON Python interface not found: install HALCON, then "
                           "pip install mvtec-halcon==<version matching HALCON, e.g. 24111.0.0>")


def _one(v):
    """HALCON returns tuples as lists, even for a single value."""
    return v[0] if isinstance(v, (list, tuple)) else v


# ---------------------------------------------------------------- camera
class Camera:
    """Webcam through the HALCON acquisition interface (DirectShow on Windows), or image files."""

    def __init__(self, interface=C.ACQ_INTERFACE, device=C.ACQ_DEVICE, settings=None):
        require_halcon()
        self.handle = ha.open_framegrabber(interface, 1, 1, 0, 0, 0, 0, "default", 8, "rgb", -1,
                                           "false", "default", device, 0, -1)
        self.apply(settings if settings is not None else C.ACQ_SETTINGS)
        ha.grab_image_start(self.handle, -1)
        self._undistort = _undistortion_map()

    def settings(self) -> list:
        """Parameter names this camera driver accepts (focus, exposure, white balance...)."""
        return list(ha.get_framegrabber_param(self.handle, "available_param_names"))

    def apply(self, settings: dict) -> None:
        available = set(self.settings()) if settings else set()
        for name, value in settings.items():
            if name in available:
                ha.set_framegrabber_param(self.handle, name, value)
            else:
                print(f"camera has no parameter {name!r}; available: {sorted(available)}")

    def grab(self, frames=C.FRAMES_TO_AVERAGE):
        """One picture: the mean of `frames` consecutive frames (less noise), undistorted."""
        acc = None
        for _ in range(max(1, frames)):
            img = ha.convert_image_type(ha.grab_image_async(self.handle, -1), "real")
            acc = img if acc is None else ha.add_image(acc, img, 1.0, 0.0)
        img = ha.convert_image_type(ha.scale_image(acc, 1.0 / max(1, frames), 0.0), "byte")
        return ha.map_image(img, self._undistort) if self._undistort is not None else img

    def close(self) -> None:
        ha.close_framegrabber(self.handle)


def load_image(path):
    """Saved picture, undistorted the same way as live frames."""
    require_halcon()
    img = ha.read_image(path)
    m = _undistortion_map()
    return ha.map_image(img, m) if m is not None else img


def _undistortion_map():
    if not os.path.exists(C.CAMERA_PARAMS_FILE):
        return None
    cam = ha.read_cam_par(C.CAMERA_PARAMS_FILE)
    cam_out = ha.change_radial_distortion_cam_par("adaptive", cam, [0.0])
    return ha.gen_radial_distortion_map(cam, cam_out, "bilinear")


def image_size(img):
    w, h = ha.get_image_size(img)
    return _one(w), _one(h)


def value_channel(img):
    """Brightness as HSV value = max(R, G, B): a saturated blue part is as bright as a white one
    against the black table, unlike plain grey conversion."""
    if _one(ha.count_channels(img)) < 3:
        return img
    r, g, b = ha.decompose3(img)
    _h, _s, v = ha.trans_from_rgb(r, g, b, "hsv")
    return v


def sharpness(img, roi=None) -> float:
    """Focus score: mean edge strength. Only for comparing pictures of the same scene: move the
    camera or turn the focus ring until this number is highest."""
    gray = value_channel(img)
    if roi is not None:
        gray = ha.reduce_domain(gray, roi)
    amp = ha.sobel_amp(gray, "sum_abs", 3)
    mean, _dev = ha.intensity(roi if roi is not None else ha.get_domain(amp), amp)
    return float(_one(mean))


# ---------------------------------------------------------------- pick zone in the image
def pick_zone_region(H):
    """Polygon of the pick zone in image pixels (inverse of the image -> table homography)."""
    Hi = np.linalg.inv(H)
    (x0, x1), (y0, y1) = C.PICK_ZONE_X, C.PICK_ZONE_Y
    px = W.apply_homography(Hi, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    cols, rows = px[:, 0].tolist(), px[:, 1].tolist()
    return ha.gen_region_polygon_filled(rows, cols)


# ---------------------------------------------------------------- detection
OBJECT_MIN_BRIGHTNESS = 60   # 0-255; below this nothing counts as a part on the black table


def segment(img, roi, H):
    """Regions of the individual parts inside the pick zone."""
    v = ha.reduce_domain(value_channel(img), roi)
    polarity = "light" if C.OBJECT_POLARITY == "light" else "dark"
    region, used = ha.binary_threshold(v, "max_separability", polarity)
    if polarity == "light" and _one(used) < OBJECT_MIN_BRIGHTNESS:
        # an empty table: Otsu would split the noise of the black wood
        region = ha.threshold(v, OBJECT_MIN_BRIGHTNESS, 255)
    region = ha.opening_circle(ha.fill_up(region), 2.5)
    parts = ha.connection(region)
    # area limits in mm2 -> pixels, with the scale at the centre of the pick zone
    rows, cols = ha.area_center(roi)[1:]
    mm = W.mm_per_pixel(H, (_one(cols), _one(rows)))
    return ha.select_shape(parts, "area", "and",
                           C.MIN_OBJECT_AREA_MM2 / mm ** 2, C.MAX_OBJECT_AREA_MM2 / mm ** 2)


def describe(img, parts, H, colors=None) -> list:
    """One DetectedObject per region, in the robot base frame."""
    colors = colors if colors is not None else load_colors()
    if _one(ha.count_channels(img)) >= 3:
        channels = ha.decompose3(img)
    else:
        channels = (img, img, img)
    objects = []
    for i in range(1, _one(ha.count_obj(parts)) + 1):
        reg = ha.select_obj(parts, i)
        row, col, phi, len1, len2 = (float(_one(v)) for v in ha.smallest_rectangle2(reg))
        convexity = float(_one(ha.region_features(reg, "convexity")))
        mean_rgb = [float(_one(ha.intensity(reg, ch)[0])) for ch in channels]
        x, y, ang, length, width = W.blob_to_table(H, row, col, phi, len1, len2)
        label = W.classify_color(mean_rgb, colors)
        height = C.OBJECT_HEIGHT_MM.get(label, C.DEFAULT_OBJECT_HEIGHT_MM)
        x, y = W.correct_parallax((x, y), height)
        objects.append(W.DetectedObject(
            x=x, y=y, angle_deg=ang, length_mm=length, width_mm=width, label=label,
            defect=convexity < C.MIN_CONVEXITY, height_mm=height,
            extra={"convexity": round(convexity, 3), "rgb": [round(c) for c in mean_rgb],
                   "pixel": (round(row, 1), round(col, 1)), "region_index": i}))
    return objects


def detect(img, H, colors=None):
    """(objects, parts regions, pick-zone region) for one picture."""
    roi = pick_zone_region(H)
    parts = segment(img, roi, H)
    return describe(img, parts, H, colors), parts, roi


# ---------------------------------------------------------------- taught colours
def load_colors(path=C.COLORS_FILE) -> dict:
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_colors(colors, path=C.COLORS_FILE) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(colors, f, indent=2)


# ---------------------------------------------------------------- display
class Viewer:
    """HALCON graphics window that shows the picture and the detections."""

    def __init__(self, img, width=960):
        w, h = image_size(img)
        self.win = ha.open_window(0, 0, width, int(width * h / w), 0, "visible", "")
        ha.set_part(self.win, 0, 0, h - 1, w - 1)
        ha.set_line_width(self.win, 2)
        ha.set_draw(self.win, "margin")

    def show(self, img, roi=None, parts=None, objects=(), plans=(), text=""):
        ha.disp_obj(img, self.win)
        if roi is not None:
            ha.set_color(self.win, "yellow")
            ha.disp_obj(roi, self.win)
        if parts is not None:
            ha.set_color(self.win, "green")
            ha.disp_obj(parts, self.win)
        for obj, plan in zip(objects, plans):
            row, col = obj.extra["pixel"]
            colour = "green" if plan.ok else "red"
            msg = f"{obj.label} ({obj.x:.0f}, {obj.y:.0f})" + (" lỗi" if obj.defect else "")
            msg += f" -> {plan.drop}" if plan.ok else f"\n{plan.reason}"
            ha.disp_text(self.win, msg, "image", row, col, colour, ["box"], ["false"])
        if text:
            ha.disp_text(self.win, text, "window", 12, 12, "white", ["box_color"], ["#00000080"])

    def click(self):
        """Wait for a left click on the picture and return (row, column)."""
        row, col = ha.get_mbutton(self.win)[:2]
        return float(_one(row)), float(_one(col))

    def close(self) -> None:
        ha.close_window(self.win)
