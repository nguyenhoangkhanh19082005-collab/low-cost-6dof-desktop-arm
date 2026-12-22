"""Pack the digital twin into firmware/data/ (gzip-compressed) for the ESP32 web server.

    python digital_twin/build.py
    cd firmware && pio run -t uploadfs

Every file is stored as "<name>.gz"; the firmware serves it with Content-Encoding: gzip.
Tests and this script are left out.
"""
from __future__ import annotations

import gzip
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "firmware", "data")
SKIP_DIRS = {"test", "__pycache__"}
SKIP_IF_EXACT = "meshes_public"     # left out when the exact meshes/ folder is available
SKIP_FILES = {"build.py", "README.md", "MO_GIAO_DIEN.cmd"}
PARTITION_BYTES = 0x4E0000          # "spiffs" partition in firmware/partitions.csv


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    if os.path.isdir(DATA):
        shutil.rmtree(DATA)
    skip = SKIP_DIRS | ({SKIP_IF_EXACT} if os.path.isfile(os.path.join(HERE, "meshes", "manifest.json")) else set())
    raw = packed = count = 0
    for root, dirs, files in os.walk(HERE):
        dirs[:] = [d for d in dirs if d not in skip]
        for name in files:
            if name in SKIP_FILES:
                continue
            src = os.path.join(root, name)
            rel = os.path.relpath(src, HERE)
            dst = os.path.join(DATA, rel + ".gz")
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with open(src, "rb") as f:
                body = f.read()
            with open(dst, "wb") as f:
                f.write(gzip.compress(body, 9, mtime=0))
            raw += len(body)
            packed += os.path.getsize(dst)
            count += 1
    print(f"{count} files, {raw / 1e6:.2f} MB -> {packed / 1e6:.2f} MB in firmware/data "
          f"({100 * packed / PARTITION_BYTES:.0f} % of the file system partition)")
    return 0 if packed < PARTITION_BYTES * 0.9 else 1


if __name__ == "__main__":
    raise SystemExit(main())
