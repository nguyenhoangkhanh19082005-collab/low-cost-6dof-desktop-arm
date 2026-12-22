"""Work-cell layout and vision settings for the sorting application.

Everything is in the robot base frame: origin on the J1 axis at table level, x forward, y left,
z up, millimetres. Every position below is checked against the kinematics by
tests/test_workcell.py; run the tests again after changing any of them.
"""
from __future__ import annotations

import os

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_DIR = os.path.join(HERE, "calib")
HOMOGRAPHY_FILE = os.path.join(CALIB_DIR, "image_to_base.json")
COLORS_FILE = os.path.join(CALIB_DIR, "colors.json")          # taught reference colours
# Optional: internal camera parameters from the HDevelop Calibration Assistant (lens distortion).
# When the file exists, every image is undistorted before anything else.
CAMERA_PARAMS_FILE = os.path.join(CALIB_DIR, "camera_params.dat")

# ---------------------------------------------------------------- work cell (mm)
# Objects lie directly on the table (flat black wood) inside this rectangle; the camera region of
# interest covers it. It lies on the A4 calibration sheet of kinematics/calibrate.py, inside the
# top-down reach (101-244 mm).
PICK_ZONE_X = (120.0, 210.0)   # far edge limited by the 90 mm travel height
PICK_ZONE_Y = (-70.0, 70.0)

# Drop points (above the baskets) are taught on the real robot, not typed in: jog the arm over a
# basket in the digital twin, then run `python teach.py drop A`. Stored in calib/points.json.
POINTS_FILE = os.path.join(CALIB_DIR, "points.json")

# Lowest height for every sideways move. Raised automatically to the highest taught drop point,
# so the gripper never sweeps through a basket rim.
SAFE_Z = 90.0
# Where the arm waits while the camera takes a picture: turned to the right, out of the pick zone.
# Can be re-taught (`python teach.py wait`) if a basket ends up there.
WAIT_TCP = (55.0, -118.0, 90.0)

# Class name -> drop point name. Classes come from vision_halcon.classify(). Objects with a defect,
# and classes not listed, go to DEFAULT_DROP.
SORT_RULES = {"red": "A", "blue": "B", "green": "A", "yellow": "B"}
DEFAULT_DROP = "REJECT"

# ---------------------------------------------------------------- gripper and grasp
GAP_MAX_MM = 35.5          # fully open (J6 = +40 deg)
GAP_MIN_MM = 1.7           # fully closed
OPEN_MARGIN_MM = 8.0       # open this much wider than the object (covers ~6 mm robot error)
SQUEEZE_MM = 3.0           # close this much narrower than the object: the MG90S then holds it
MAX_OBJECT_WIDTH_MM = GAP_MAX_MM - OPEN_MARGIN_MM
MIN_TCP_Z_MM = 17.0        # jaw tips stick out 11 mm below the TCP + table margin
APPROACH_ABOVE_MM = 40.0   # pre-grasp height above the object top
DESCEND_SPEED_MM_S = 30.0
MAX_PAYLOAD_G = 50.0

# Default object height when the class does not say (mm). Measure your parts.
DEFAULT_OBJECT_HEIGHT_MM = 20.0
OBJECT_HEIGHT_MM = {}      # e.g. {"red": 25.0}

# ---------------------------------------------------------------- camera
# Measured with a ruler after mounting: lens position above the table (base frame, mm).
# Used to correct the parallax of tall objects (their top looks further from the camera axis).
CAMERA_POSITION_MM = (180.0, 0.0, 450.0)

# HALCON acquisition. Use the HDevelop Image Acquisition Assistant to find the interface and
# device strings for your webcam, then copy them here.
ACQ_INTERFACE = "DirectShow"
ACQ_DEVICE = "default"
# Applied only if the camera reports the parameter (see vision_halcon.Camera.settings()).
# Manual focus and exposure keep every picture identical; auto modes drift between shots.
ACQ_SETTINGS = {}
# Average this many frames per picture: lowers sensor noise (does not fix a blurred lens).
FRAMES_TO_AVERAGE = 4

# Segmentation: the table is black, so most parts are brighter than it. Use "dark" only for parts
# darker than the table (then put a white sheet under the pick zone instead).
OBJECT_POLARITY = "light"
MIN_OBJECT_AREA_MM2 = 60.0
MAX_OBJECT_AREA_MM2 = 2500.0
# Outline defect check: convexity of a good part is close to 1. Dents and bent edges lower it.
MIN_CONVEXITY = 0.93
