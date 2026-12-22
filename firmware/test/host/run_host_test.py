"""Compile and run the host tests (needs `pip install ziglang`): kinematics in float and double precision,
then the firmware motion controller."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.normpath(os.path.join(HERE, "..", ".."))
SRC = os.path.join(FW, "lib", "robot_kinematics", "src")
rc = 0
for flags, name in (([], "float"), (["-DRK_USE_DOUBLE"], "double")):
    exe = os.path.join(HERE, f"host_test_{name}.exe")
    cmd = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O2", "-Wall", "-Wextra", *flags,
           "-I", SRC, "-I", HERE, os.path.join(HERE, "test_main.cpp"), os.path.join(SRC, "robot_kinematics.cpp"),
           "-o", exe]
    subprocess.run(cmd, check=True)
    rc |= subprocess.run([exe]).returncode

# Motion controller (firmware/src/motion.cpp) with Arduino stand-ins, double precision so the
# routing decisions can be compared exactly with the JavaScript planner.
exe = os.path.join(HERE, "host_test_motion.exe")
STUBS = os.path.join(HERE, "stubs")
cmd = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-DRK_USE_DOUBLE",
       "-I", STUBS, "-I", SRC, "-I", HERE, "-I", os.path.join(FW, "include"), "-I", os.path.join(FW, "src"),
       os.path.join(HERE, "test_motion.cpp"), os.path.join(FW, "src", "motion.cpp"),
       os.path.join(SRC, "robot_kinematics.cpp"), os.path.join(STUBS, "servo_stub.cpp"), "-o", exe]
subprocess.run(cmd, check=True)
rc |= subprocess.run([exe]).returncode
sys.exit(rc)
