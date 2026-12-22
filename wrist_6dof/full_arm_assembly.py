"""Ghep TOAN BO canh tay 6 bac: Base, Waist, Arm 01, Arm 02 cua tac gia + cum co tay moi (thay Arm 03).
Xuat 1 file GLB lap rap co mau (ten tung chi tiet) + 1 file STL gop + hinh render, va kiem tra va cham co tay voi Arm 02.
Chay: python full_arm_assembly.py"""
import os, sys, struct
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wrist_cad as W
import covers_cad as C
import cadquery as cq
from OCP.StlAPI import StlAPI_Reader
from OCP.TopoDS import TopoDS_Shape

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.join(HERE, "..", "Robotic arm stl files")
OUT = W.OUT
AUTHOR = {"Base": "Robotic Arm 3D Model - Base.stl",
          "Waist": "Robotic Arm 3D Model - Waist.stl",
          "Arm01": "Robotic Arm 3D Model - Arm 01.stl",
          "Arm02": "Robotic Arm 3D Model - Arm 02 v3.stl"}

# ---- truc J4 trong he toa do lap rap cua tac gia (do tu STL):
#  Arm 02 NGHIENG trong file goc: truc doc Arm 02 = U, truc khop khuyu = NS (phap tuyen mat ben Arm 02).
#  2 lo vit tai MG90S trong Arm 02 (cat tai x = 110): y = -260.12 / -232.47, z = -68.41.
#  Truc ra servo lech 5.4 mm tu trung diem 2 lo (khop lo tam cua Arm 03 cua tac gia).
#  Mat tai servo tua vao go Arm 02 tai s = -2.98 mm (s tinh doc U tu diem P0); mat tren dau Arm 02 o s = 7.02.
U  = np.array([0.9839, 0.0625, 0.1676]); U /= np.linalg.norm(U)
NS = np.array([0.1679, 0.0, -0.9858]); NS -= NS.dot(U) * U; NS /= np.linalg.norm(NS)
P0 = np.array([110.0, -246.295 + 5.4, -68.41])
S_TAB_SEAT = -2.98
S_HORN = S_TAB_SEAT + (W.SV_SPLINE + W.HORN_UP - W.SV_TAB_Z - W.SV_TAB_T)   # dinh horn J4
XW = U
ZW = -NS                                   # truc J5 song song truc khuyu
YW = np.cross(ZW, XW)
ORIGIN = P0 + S_HORN * U
R_W = np.stack([XW, YW, ZW], 1)            # cot = truc co tay trong he tac gia
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
T_W = gp_Trsf()
T_W.SetValues(*[float(v) for v in (R_W[0, 0], R_W[0, 1], R_W[0, 2], ORIGIN[0],
                                   R_W[1, 0], R_W[1, 1], R_W[1, 2], ORIGIN[1],
                                   R_W[2, 0], R_W[2, 1], R_W[2, 2], ORIGIN[2])])


def to_world(wp):
    return cq.Workplane().add(cq.Shape.cast(BRepBuilderAPI_Transform(wp.val().wrapped, T_W, True).Shape()))


def world_to_wrist(T):
    return (T - ORIGIN) @ R_W


def load_tris(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def load_stl_shape(path):
    sh = TopoDS_Shape()
    StlAPI_Reader().Read(sh, path)
    return cq.Workplane().add(cq.Shape.cast(sh))


def tris_of(wp, tol=0.1):
    vs, fs = wp.val().tessellate(tol, 0.2)
    v = np.array([(p.x, p.y, p.z) for p in vs])
    return v[np.array(fs)]


def j4_dummy():
    """MG90S cua J4 trong Arm 02: truc ra doc +X co tay, than lech ve -Y co tay (theo 2 lo tai)."""
    s = W.servo_dummy().rotate((0, 0, 0), (1, 1, 1), 120)      # x->y, y->z, z->x
    return to_world(s.translate((-(W.SV_SPLINE + W.HORN_UP), 0, 0)))


def wrist_parts(j6_open=10.0):
    parts = [("W1_partA", W.part_a(), (0.25, 0.5, 0.95)),
             ("W2_partB", W.part_b(), (1.0, 0.6, 0.15)),
             ("Servo_J5_MG90S", W.place_j5_dummy(), (0.3, 0.3, 0.35)),
             ("Servo_J6_MG90S", W.place_j6_dummy(), (0.3, 0.3, 0.35))]
    for n, p in W.place_gripper(j6_open).items():
        parts.append((n, p, (0.3, 0.8, 0.35) if n.startswith("W6") else (0.85, 0.8, 0.3)))
    return [(n, to_world(p), c) for n, p, c in parts]


def roll_clearance(wrist, arm02_tris):
    """Moi thu tren cum co tay quay quanh truc J4. Xet theo ban kinh r tu truc J4:
    mat gan nhat cua co tay (x nho nhat) phai nam truoc mat xa nhat cua Arm 02 (x lon nhat) o cung r,
    voi MOI goc quay -> chi can so sanh theo tung khoang r."""
    def rx(v):
        v = world_to_wrist(v)
        return np.hypot(v[:, 1], v[:, 2]), v[:, 0]
    a2 = arm02_tris.reshape(-1, 3)
    # lay them trung diem canh de day hon
    a2 = np.concatenate([a2, arm02_tris.mean(1)])
    r2, x2 = rx(a2)
    wv = np.concatenate([tris_of(p, 0.05).reshape(-1, 3) for n, p, c in wrist])
    rw, xw = rx(wv)
    worst = 1e9
    for lo in np.arange(0, 40, 1.0):
        m2 = (r2 >= lo) & (r2 < lo + 1.0)
        mw = (rw >= lo) & (rw < lo + 1.0)
        if m2.any() and mw.any():
            gap = xw[mw].min() - x2[m2].max()
            worst = min(worst, gap)
            if gap < 0.3:
                print(f"   r {lo:4.1f}-{lo+1:4.1f} mm: khe {gap:+.2f} mm")
    return worst


def render(items, fname, views, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    # doi truc: Y tac gia huong xuong (-Y la len) -> ve (X, Z, -Y)
    conv = lambda t: np.stack([t[..., 0], t[..., 2], -t[..., 1]], -1)
    allv = np.concatenate([conv(t).reshape(-1, 3) for t, _ in items])
    mn, mx = allv.min(0), allv.max(0)
    c = (mn + mx) / 2
    r = (mx - mn).max() / 2
    fig = plt.figure(figsize=(7 * len(views), 7))
    L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
    for i, (el, az) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1, projection="3d")
        for t, col in items:
            t = conv(t)
            n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
            sh = 0.35 + 0.65 * np.abs(n @ L)
            ax.add_collection3d(Poly3DCollection(t, facecolors=np.clip(np.array(col)[None] * sh[:, None], 0, 1),
                                                 linewidths=0))
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(el, az)
        ax.set_axis_off()
    fig.suptitle(title)
    plt.tight_layout()
    plt.savefig(fname, dpi=80)
    plt.close(fig)


if __name__ == "__main__":
    author_col = {"Base": (0.25, 0.25, 0.28), "Waist": (0.85, 0.85, 0.85),
                  "Arm01": (0.92, 0.92, 0.92), "Arm02": (0.85, 0.85, 0.85)}
    author_tris = {k: load_tris(os.path.join(STL_DIR, f)) for k, f in AUTHOR.items()}
    wrist = wrist_parts(10.0)
    # servo MG996R gia o vai/khuyu + vo boc (vo giu dung vi tri da kiem tra trong covers_cad)
    extra = [("Servo_J2_MG996R", C.place(C.mg996r_dummy(), C.J2), (0.3, 0.3, 0.35)),
             ("Servo_J3_MG996R", C.place(C.mg996r_dummy(), C.J3), (0.3, 0.3, 0.35)),
             ("C1_vo_servo_vai_J2", C.place(C.cover_j2(), C.J2), (0.95, 0.95, 0.97)),
             ("C2_vo_servo_khuyu_J3", C.place(C.cover_j3(), C.J3), (0.95, 0.95, 0.97))]
    j4 = j4_dummy()

    print(f"Dinh horn J4 (goc co tay) = {ORIGIN.round(2)}, truc J4 = {U.round(4)}")
    print("Kiem tra khe ho khi J4 quay 360 do (cum co tay so voi dau Arm 02):")
    gap = roll_clearance(wrist, author_tris["Arm02"])
    print(f"   khe nho nhat = {gap:.2f} mm  ->  {'OK' if gap > 0 else 'VA CHAM'}")

    # ---- 1 file lap rap co mau
    asm = cq.Assembly(name="Robot_6DOF")
    for k, f in AUTHOR.items():
        asm.add(load_stl_shape(os.path.join(STL_DIR, f)), name=f"Tacgia_{k}", color=cq.Color(*author_col[k]))
    asm.add(j4, name="Servo_J4_MG90S", color=cq.Color(0.3, 0.3, 0.35))
    for n, p, c in extra:
        asm.add(p, name=n, color=cq.Color(*c))
    for n, p, c in wrist:
        asm.add(p, name=n, color=cq.Color(*c))
    # STEP tu luoi tam giac nang >140 MB -> xuat GLB (co mau, mo bang 3D Viewer cua Windows / Fusion / Blender)
    glb = os.path.join(OUT, "ROBOT_6DOF_hoan_chinh.glb")
    asm.export(glb, tolerance=0.05, angularTolerance=0.2)
    print("Da luu", glb, f"{os.path.getsize(glb)/1e6:.1f} MB")

    # ---- 1 file STL gop (xem nhanh / slicer xem thu)
    all_tris = list(author_tris.values()) + [tris_of(j4, 0.05)] + [tris_of(p, 0.05) for _, p, _ in wrist + extra]
    T = np.concatenate(all_tris).astype(np.float32)
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
    rec = np.zeros(len(T), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"] = nrm; rec["v"] = T.reshape(-1, 9)
    stl = os.path.join(OUT, "ROBOT_6DOF_hoan_chinh.stl")
    with open(stl, "wb") as f:
        f.write(b"Robot 6DOF full assembly".ljust(80, b" "))
        f.write(struct.pack("<I", len(T)))
        f.write(rec.tobytes())
    print("Da luu", stl, f"{os.path.getsize(stl)/1e6:.1f} MB")

    # ---- hinh render
    items = [(author_tris[k], author_col[k]) for k in AUTHOR] + [(tris_of(j4, 0.2), (0.3, 0.3, 0.35))] + \
            [(tris_of(p, 0.2), c) for _, p, c in wrist + extra]
    render(items, os.path.join(OUT, "render_ROBOT_6DOF_hoan_chinh.png"), [(15, -60), (10, 200)],
           "Robot 6 bac: phan cua tac gia (trang/xam) + cum co tay moi (xanh/cam/xanh la)")
    zoom = [(author_tris["Arm02"], author_col["Arm02"]), (tris_of(j4, 0.1), (0.3, 0.3, 0.35))] + \
           [(tris_of(p, 0.1), c) for _, p, c in wrist]
    render(zoom, os.path.join(OUT, "render_co_tay_tren_Arm02.png"), [(20, -60), (20, 120)],
           "Cum co tay lap tren dau Arm 02")
    print("render xong")
