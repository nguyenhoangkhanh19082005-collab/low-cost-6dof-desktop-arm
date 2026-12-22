"""Kiem tra va cham + render cum co tay. Chay: python check_wrist.py"""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wrist_cad as W
import cadquery as cq

A = W.part_a()
B = W.part_b()
J5 = W.place_j5_dummy()
J6 = W.place_j6_dummy()


def vol(a, b):
    try:
        v = a.intersect(b).val().Volume()
    except Exception:
        v = 0.0
    return v


def rot5(shape, deg):
    return shape.rotate((W.A_J5, 0, 0), (W.A_J5, 0, 1), deg)


import itertools


def union_all(shapes):
    u = shapes[0]
    for x in shapes[1:]:
        u = u.union(x)
    return u


def grip_report(deg):
    g = W.place_gripper(deg)
    worst = 0.0
    names = list(g)
    for a, b in itertools.combinations(names, 2):
        v = vol(g[a], g[b])
        if v > 0.01:
            print(f"     {a} x {b}: {v:.2f}")
        worst = max(worst, v)
    for n in names:
        for other, sh in (("B", B), ("servo J6", J6)):
            v = vol(g[n], sh)
            if v > 0.01:
                print(f"     {n} x {other}: {v:.2f}")
            worst = max(worst, v)
    return worst, g


print("=== Va cham tinh (mm3, ~0 la tot) ===")
pairs = {"A x J5servo": (A, J5), "B x J6servo": (B, J6), "A x B": (A, B), "B x J5servo": (B, J5)}
for k, (a, b) in pairs.items():
    print(f"  {k:18s} {vol(a, b):8.2f}")

print("=== Quet J6: moi cap chi tiet kep voi nhau + voi B + servo J6 (+ = mo, - = dong) ===")
for deg in (40, 30, 20, 10, 0, -10, -20, -30, -34, -36):
    psi, gap = W.gripper_state(deg)
    worst, _ = grip_report(deg)
    print(f"  J6 {deg:+4d} deg (tay quay {psi:5.1f}, ho kep {gap:5.1f} mm): giao lon nhat {worst:7.2f} mm3")

print("=== Quet J5 (B + J6 + co cau kep quay quanh truc J5) ===")
for gdeg in (40, -30):
    moving = union_all([B, J6] + list(W.place_gripper(gdeg).values()))
    fixed = A.union(J5)
    for deg in (-100, -90, -60, -30, 30, 60, 90, 100):
        print(f"  kep {gdeg:+3d}, J5 = {deg:+4d} deg : giao {vol(rot5(moving, deg), fixed):8.2f} mm3")

# ---------------------------------------------------------------- render
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def tris(shape, tol=0.2):
    vs, fs = shape.val().tessellate(tol, 0.3)
    v = np.array([(p.x, p.y, p.z) for p in vs])
    return v[np.array(fs)]


def render(items, fname, views, title):
    fig = plt.figure(figsize=(6 * len(views), 6))
    allv = np.concatenate([tris(s).reshape(-1, 3) for s, _ in items])
    mn, mx = allv.min(0), allv.max(0)
    c = (mn + mx) / 2
    r = (mx - mn).max() / 2
    for i, (el, az) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1, projection="3d")
        for s, col in items:
            t = tris(s)
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
            L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
            sh = 0.35 + 0.65 * np.abs(n @ L)
            fc = np.clip(np.array(col)[None, :] * sh[:, None], 0, 1)
            ax.add_collection3d(Poly3DCollection(t, facecolors=fc, linewidths=0))
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(el, az)
        ax.set_xlabel("X (doc cang tay)"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
    fig.suptitle(title)
    plt.tight_layout()
    plt.savefig(fname, dpi=80)
    plt.close(fig)


OUT = W.OUT
G = W.place_gripper(10)
items = [(A, (0.25, 0.5, 0.95)), (B, (1.0, 0.6, 0.15)), (J5, (0.35, 0.35, 0.4)), (J6, (0.35, 0.35, 0.4))] + \
        [(sh, (0.3, 0.8, 0.35) if n.startswith("W6") else (0.85, 0.85, 0.3)) for n, sh in G.items()]
render(items, os.path.join(OUT, "render_assembly.png"), [(25, -55), (20, 130), (85, -90)],
       "Cum co tay: A (xanh) + B (cam) + banh rang/thanh noi (vang) + ngam (xanh la) + servo (xam)")
views_top = [(88, -90)]
for deg, nm in ((40, "mo_het"), (0, "giua"), (-30, "gan_dong")):
    G = W.place_gripper(deg)
    psi, gap = W.gripper_state(deg)
    its = [(B, (1.0, 0.6, 0.15))] + \
          [(sh, (0.3, 0.8, 0.35) if n.startswith("W6") else (0.85, 0.85, 0.3)) for n, sh in G.items()]
    render(its, os.path.join(OUT, f"render_kep_{nm}.png"), [(88, -90), (25, -60)],
           f"Kep ngam song song: servo J6 {deg:+d} do, ho kep {gap:.0f} mm")
print("render xong")
