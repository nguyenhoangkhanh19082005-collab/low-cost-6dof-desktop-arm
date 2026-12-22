"""Gom TAT CA chi tiet can in thanh 1 goi zip gui cho nguoi in.
- 4 chi tiet cua tac gia (Base, Waist, Arm 01, Arm 02 v3): trong file goc bi nghieng ~10 do theo vi tri lap rap,
  o day xoay ve thang truc va dat xuong mat ban z = 0 (khong doi hinh dang).
- 7 chi tiet co tay moi: xoay san theo huong in khuyen nghi.
Chay: python export_print_pack.py  -> ../GOI_IN_3D_robot6dof.zip"""
import os, sys, struct, shutil, zipfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wrist_cad as W
import covers_cad as C
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
STL_DIR = os.path.join(ROOT, "Robotic arm stl files")
PACK = os.path.join(ROOT, "GOI_IN_3D_robot6dof")
ZIP = PACK + ".zip"


def load_tris(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def save_tris(path, T, name):
    T = T.astype(np.float32)
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(T), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"] = nrm
    rec["v"] = T.reshape(-1, 9)
    with open(path, "wb") as f:
        f.write(name.encode()[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(T)))
        f.write(rec.tobytes())


def principal_frame(T):
    """3 truc vuong goc theo cac mat phang lon nhat cua chi tiet."""
    N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    ar = np.linalg.norm(N, axis=1)
    N = N / (ar[:, None] + 1e-12)
    groups = {}
    for k, a, n in zip(map(tuple, np.round(np.abs(N) * 20).astype(int)), ar, N):
        n = n if n[np.argmax(np.abs(n))] > 0 else -n
        g = groups.setdefault(k, [0.0, np.zeros(3)])
        g[0] += a
        g[1] += a * n
    dirs = [s / np.linalg.norm(s) for a, s in sorted(groups.values(), key=lambda v: -v[0])]
    e1 = dirs[0]
    e2 = next(v for v in dirs[1:] if abs(v @ e1) < 0.1)
    e2 = e2 - (e2 @ e1) * e1
    e2 /= np.linalg.norm(e2)
    return np.array([e1, e2, np.cross(e1, e2)])


def straighten(T, up=None):
    """Xoay ve thang truc (mat lon nhat nam ngang), dat tren z = 0, tam o goc XY.
    up: huong 'len tren' trong file lap rap (Base/Waist dung dung chieu nhu khi lap)."""
    R = principal_frame(T)
    R = R[[1, 2, 0]]          # mat lon nhat (e1) -> truc Z: chi tiet nam phang tren ban
    if np.linalg.det(R) < 0:
        R[2] *= -1
    if up is not None and R[2] @ np.asarray(up, float) < 0:
        R[2] *= -1
        R[0] *= -1
    P = T @ R.T
    mn, mx = P.reshape(-1, 3).min(0), P.reshape(-1, 3).max(0)
    return P - np.array([(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, mn[2]])


def on_bed(wp, rot=None):
    """rot: list (truc, goc) xoay lan luot; roi dat chi tiet len mat ban z = 0, tam o goc XY."""
    for axis, deg in (rot or []):
        wp = wp.rotate((0, 0, 0), axis, deg)
    bb = wp.val().BoundingBox()
    return wp.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))


if __name__ == "__main__":
    if os.path.isdir(PACK):
        shutil.rmtree(PACK)
    os.makedirs(PACK)
    UP = (0, -1, 0)           # trong file goc cua tac gia, huong len tren la -Y
    author = [("01_Base_IN_1_CAI_INFILL_30", "Robotic Arm 3D Model - Base.stl", UP),
              ("02_Waist_IN_1_CAI_INFILL_40", "Robotic Arm 3D Model - Waist.stl", UP),
              ("03_Arm01_IN_1_CAI_INFILL_40", "Robotic Arm 3D Model - Arm 01.stl", None),
              ("04_Arm02_IN_1_CAI_INFILL_30", "Robotic Arm 3D Model - Arm 02 v3.stl", None)]
    for name, f, up in author:
        T = straighten(load_tris(os.path.join(STL_DIR, f)), up)
        save_tris(os.path.join(PACK, name + ".stl"), T, name)
        ext = T.reshape(-1, 3).max(0) - T.reshape(-1, 3).min(0)
        print(f"{name}: {ext.round(1)} mm")

    wrist = [
        ("05_W1_partA_IN_1_CAI_INFILL_40", W.part_a(), [((0, 1, 0), -90)]),          # mat dia (hoc horn) up xuong ban
        ("06_W2_partB_IN_1_CAI_INFILL_40", W.part_b(), []),                          # mat duoi deck xuong ban
        ("07_W3_banh_rang_chu_dong_IN_1_CAI_INFILL_60", W.gear_crank(True), []),     # mat co hoc horn xuong ban
        ("08_W4_banh_rang_bi_dong_IN_1_CAI_INFILL_60", W.gear_crank(False), []),
        ("09a_W5_thanh_noi_so1_IN_1_CAI_INFILL_100", W.front_link(), []),   # can 2 thanh -> 2 file giong nhau
        ("09b_W5_thanh_noi_so2_IN_1_CAI_INFILL_100", W.front_link(), []),
        ("10_W6a_ngam_kep_trai_IN_1_CAI_INFILL_40", W.jaw(+1), [((1, 0, 0), 180)]),  # mat phang rong tren cung xuong ban
        ("11_W6b_ngam_kep_phai_IN_1_CAI_INFILL_40", W.jaw(-1), [((1, 0, 0), 180)]),
        ("12_C1_vo_servo_vai_J2_IN_1_CAI_INFILL_20", C.cover_j2(), [((1, 0, 0), 180)]),     # mieng vo + bich up xuong ban
        ("13_C2_vo_servo_khuyu_J3_IN_1_CAI_INFILL_20", C.cover_j3(), [((1, 0, 0), 180)]),
    ]
    for name, wp, rot in wrist:
        p = on_bed(wp, rot)
        cq.exporters.export(p, os.path.join(PACK, name + ".stl"), tolerance=0.02, angularTolerance=0.15)
        bb = p.val().BoundingBox()
        print(f"{name}: {[round(v, 1) for v in (bb.xlen, bb.ylen, bb.zlen)]} mm, "
              f"{p.val().Volume() / 1000:.2f} cm3")

    for extra in ("PHIEU_IN_3D.txt",):
        src = os.path.join(HERE, extra)
        if os.path.exists(src):
            shutil.copy(src, PACK)
    img = os.path.join(W.OUT, "render_ROBOT_6DOF_hoan_chinh.png")
    if os.path.exists(img):
        shutil.copy(img, os.path.join(PACK, "00_anh_tay_robot_hoan_chinh.png"))

    # anh xem truoc tung chi tiet tren ban in
    import glob
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    files = sorted(glob.glob(os.path.join(PACK, "*.stl")))
    fig = plt.figure(figsize=(16, 16))
    L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
    for i, f in enumerate(files):
        T = load_tris(f)
        ax = fig.add_subplot(4, 4, i + 1, projection="3d")
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        sh = 0.35 + 0.65 * np.abs(n @ L)
        ax.add_collection3d(Poly3DCollection(T, facecolors=np.clip(np.array([0.3, 0.6, 0.95])[None] * sh[:, None], 0, 1),
                                             linewidths=0))
        mn, mx = T.reshape(-1, 3).min(0), T.reshape(-1, 3).max(0)
        c = (mn + mx) / 2; r = (mx - mn).max() / 2
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(0, 2 * r)
        ax.view_init(25, -60)
        ax.set_title(os.path.basename(f)[:-4] + f"\n{(mx - mn).round(0)} mm", fontsize=8)
    fig.suptitle("Cac chi tiet can in (da dat san tren mat ban, mat duoi = mat ban in)")
    plt.tight_layout()
    plt.savefig(os.path.join(PACK, "00_xem_truoc_cac_chi_tiet.png"), dpi=70)
    plt.close(fig)

    if os.path.exists(ZIP):
        os.remove(ZIP)
    with zipfile.ZipFile(ZIP, "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(PACK)):
            z.write(os.path.join(PACK, f), os.path.join("GOI_IN_3D_robot6dof", f))
    print("Da tao", ZIP, f"{os.path.getsize(ZIP) / 1e6:.1f} MB")
