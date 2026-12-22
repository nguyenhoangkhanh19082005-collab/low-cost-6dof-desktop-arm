"""Export light-weight meshes of the arm for the web digital twin .

Parts are grouped by link and colour, decimated, and written as binary STL in the base frame at
the zero pose (mm). The browser places each group with the joint frames from kinematics.js.
Two sets are written:
  digital_twin/meshes/         exact shapes, for local use and for the ESP32. Not in Git.
  digital_twin/meshes_public/  the original author's four parts replaced by simplified stand-ins. In Git.
Gripper parts that move with J6 are kept apart, with the pivot data needed to animate them.
"""
from __future__ import annotations

import json
import os
import struct
from collections import defaultdict

import numpy as np

import cad_bridge

OUT_LOCAL = os.path.join(cad_bridge.HERE, "..", "digital_twin", "meshes")           # not in Git
OUT_PUBLIC = os.path.join(cad_bridge.HERE, "..", "digital_twin", "meshes_public")   # in Git
TARGET_TOTAL_TRIS = 28000

ANIM = {"W3": "drive", "horn_J6": "drive", "cscrew_J6": "drive", "s_hJ6_0": "drive", "s_hJ6_1": "drive",
        "W4": "idler", "W5a": "link_a", "W5b": "link_b", "W6a": "jaw_a", "pin_rear0": "jaw_a",
        "pin_front0": "jaw_a", "W6b": "jaw_b", "pin_rear1": "jaw_b", "pin_front1": "jaw_b"}


def indexed(tris):
    v = tris.reshape(-1, 3)
    uniq, inv = np.unique(np.round(v, 3), axis=0, return_inverse=True)
    return uniq, inv.reshape(-1, 3)


def decimate(tris, keep):
    if keep >= 0.98 or len(tris) < 150:
        return tris
    import fast_simplification
    pts, faces = indexed(tris)
    p2, f2 = fast_simplification.simplify(pts.astype(np.float32), faces.astype(np.int64), 1 - keep)
    return p2[f2]


def write_stl(path, tris):
    t = np.asarray(tris, np.float32)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, t
    with open(path, "wb") as f:
        f.write(b"robot6dof digital twin".ljust(80, b" "))
        f.write(struct.pack("<I", len(t)))
        f.write(rec.tobytes())


def export(cad, out):
    import full_arm_assembly as F
    import wrist_cad as W
    groups = defaultdict(list)
    for n, link in cad.groups.items():
        if n == "Board":
            continue
        col = tuple(round(c, 2) for c in cad.parts[n]["col"])
        groups[(link, col, ANIM.get(n))].append(cad.vertices_base(n).reshape(-1, 3, 3))
    total = sum(sum(len(t) for t in g) for g in groups.values())
    keep = TARGET_TOTAL_TRIS / total
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        if f.endswith(".stl"):
            os.remove(os.path.join(out, f))
    manifest = []
    n_out = 0
    for i, ((link, col, anim), parts) in enumerate(sorted(groups.items(), key=lambda kv: (kv[0][0], str(kv[0][2])))):
        tris = decimate(np.concatenate(parts), keep)
        name = f"l{link}_{i:02d}.stl"
        write_stl(os.path.join(out, name), tris)
        manifest.append({"file": name, "link": link, "color": col, "anim": anim})
        n_out += len(tris)
    rw = cad.B @ F.R_W                          # wrist frame (x along J4, z along J5) in base coordinates
    ow = cad.to_base(F.ORIGIN)
    data = {"meshes": manifest,
            "gripper": {"R": rw.tolist(), "origin": ow.tolist(), "XG": W.XG, "GCD": W.GCD,
                        "LINK_FX": W.LINK_FX, "CRANK_L": W.CRANK_L, "PSI_REF": W.PSI_REF, "J6_ASSEMBLY": 10.0}}
    with open(os.path.join(out, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    size = sum(os.path.getsize(os.path.join(out, m["file"])) for m in manifest)
    print(f"{len(manifest)} mesh groups, {total} -> {n_out} triangles, {size / 1e6:.2f} MB in {os.path.basename(out)}/")



def main():
    cad = cad_bridge.load()
    export(cad, OUT_LOCAL)
    export(cad.publishable(), OUT_PUBLIC)


if __name__ == "__main__":
    main()
