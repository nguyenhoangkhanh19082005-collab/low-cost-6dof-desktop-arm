"""Build firmware/arduino/giao_dien_web.bin: the digital twin as a LittleFS image for the ESP32.

    python firmware/make_web_image.py

Arduino IDE 2 cannot upload a file system by itself. This image is written to the board with
firmware/arduino/NAP_GIAO_DIEN_WEB.cmd. With PlatformIO use `pio run -t uploadfs` instead.
"""
from __future__ import annotations

import csv
import glob
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "arduino", "giao_dien_web.bin")


def find_mklittlefs() -> str:
    """The tool comes with the ESP32 board package (Arduino IDE) and with PlatformIO."""
    places = [os.path.join(os.environ.get("LOCALAPPDATA", ""), "Arduino15/packages/esp32/tools/mklittlefs/*/mklittlefs.exe"),
              os.path.expanduser("~/.platformio/packages/tool-mklittlefs/mklittlefs*")]
    for pattern in places:
        found = [p for p in sorted(glob.glob(pattern)) if os.path.isfile(p) and p.endswith((".exe", "mklittlefs"))]
        if found:
            return found[-1]
    raise SystemExit("mklittlefs not found: install the esp32 board package in the Arduino IDE first")


def partition() -> tuple[int, int]:
    with open(os.path.join(HERE, "partitions.csv"), encoding="utf-8") as f:
        for row in csv.reader(line for line in f if not line.startswith("#")):
            if row and row[0].strip() == "spiffs":
                return int(row[3], 0), int(row[4], 0)
    raise SystemExit("no spiffs partition in partitions.csv")


def main() -> int:
    subprocess.run([sys.executable, os.path.join(HERE, "..", "digital_twin", "build.py")], check=True)
    offset, size = partition()
    subprocess.run([find_mklittlefs(), "-c", os.path.join(HERE, "data"), "-b", "4096", "-p", "256",
                    "-s", str(size), OUT], check=True, stdout=subprocess.DEVNULL)
    print(f"{OUT}\n{os.path.getsize(OUT)} bytes, flash address 0x{offset:X}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
