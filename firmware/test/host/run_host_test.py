"""Compile and run the host tests (needs `pip install ziglang`): kinematics in float and double precision,
then the firmware motion controller and the application layer (power loss, supply, button)."""
import os
import re
import subprocess
import sys
import tempfile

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

# Application layer (firmware/src/robot.cpp) with a fake clock and flash, supply sensing switched on.
json_lib = next((d for d in (os.path.join(FW, ".pio", "libdeps", "esp32s3", "ArduinoJson", "src"),
                             os.environ.get("ARDUINOJSON_SRC", "")) if os.path.isfile(os.path.join(d, "ArduinoJson.h"))), None)
if json_lib is None:
    print("SKIPPED robot.cpp test: run `pio pkg install` in firmware/ first (needs ArduinoJson)")
else:
    exe = os.path.join(HERE, "host_test_robot.exe")
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(FW, "include", "config.h"), encoding="utf-8") as f:
            config = f.read()
        config, n = re.subn(r"kVbusSensePin = -?\d+;", "kVbusSensePin = 10;", config)
        assert n == 1, "kVbusSensePin not found in config.h"
        with open(os.path.join(tmp, "config.h"), "w", encoding="utf-8") as f:
            f.write(config)
        cmd = [sys.executable, "-m", "ziglang", "c++", "-std=c++17", "-O2", "-Wall", "-Wextra",
               "-DARDUINOJSON_ENABLE_STD_STREAM=1", "-DARDUINOJSON_ENABLE_ARDUINO_STRING=0",
               "-I", tmp, "-I", os.path.join(HERE, "stubs_robot"), "-I", SRC, "-I", os.path.join(FW, "src"),
               "-isystem", json_lib, os.path.join(HERE, "test_robot.cpp"), os.path.join(FW, "src", "motion.cpp"),
               os.path.join(SRC, "robot_kinematics.cpp"), "-o", exe]
        subprocess.run(cmd, check=True)
    rc |= subprocess.run([exe]).returncode
sys.exit(rc)
