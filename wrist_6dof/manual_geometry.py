"""Toan bo chi tiet cua canh tay (in 3D + servo + horn + vit + chot) dat dung vi tri lap,
trong he toa do lap rap cua tac gia (huong len = -Y). Dung cho sach huong dan lap (assembly_manual.py).

Vi tri lo vit cua chi tiet tac gia do bang cach cat lop STL va khop duong tron (xem DANH_SACH_MUA_SAM.md muc D)."""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadquery as cq
import wrist_cad as W
import covers_cad as C
import full_arm_assembly as F

UPW = np.array([0.0, -1.0, 0.0])                         # huong len
NSJ = np.array([0.1679, 0.0, -0.9858]); NSJ /= np.linalg.norm(NSJ)   # truc vai / khuyu (a)
FWJ = np.cross(UPW, NSJ)                                  # huong ve phia truoc


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def tris(wp, tol=0.08):
    return F.tris_of(wp, tol)


def frame_apply(T, R, o):
    """R: ma tran cot = truc cuc bo trong he the gioi."""
    return T @ R.T + o


# ----------------------------------------------------------------- mo hinh chi tiet mua san
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def zcyl(x, y, z0, z1, r):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def mg996r_body(shaft_x, tab_z0, horn_bottom):
    """MG996R trong he cuc bo: tam than o goc XY, truc ra huong +Z tai x = shaft_x.
    tab_z0 = mat duoi tai. Kich thuoc theo datasheet."""
    zb = tab_z0 - 26.6
    b = box(-20.35, 20.35, -9.85, 9.85, zb, zb + 36.6).edges("|Z").fillet(1.0)
    b = b.union(box(-26.8, 26.8, -9.85, 9.85, tab_z0, tab_z0 + 2.5))
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.cut(zcyl(sx * 24.0, sy * 5.0, tab_z0 - 1, tab_z0 + 4, 2.2))
    top = zb + 36.6
    b = b.union(zcyl(shaft_x, 0, top, min(top + 3.0, horn_bottom), 7.0))
    b = b.union(zcyl(shaft_x, 0, top, horn_bottom, 2.9))
    return b


def round_horn(shaft_x, z_top, t=2.5):
    h = zcyl(shaft_x, 0, z_top - t, z_top, 10.5).union(zcyl(shaft_x, 0, z_top - t - 3, z_top, 4.5))
    for r in (7.25, 9.0):
        for k in range(4):
            a = math.radians(90 * k)
            h = h.cut(zcyl(shaft_x + r * math.cos(a), r * math.sin(a), z_top - t - 4, z_top + 1, 0.8))
    return h.cut(zcyl(shaft_x, 0, z_top - t - 4, z_top + 1, 1.6))


# Distances (mm) from the servo axis of the two horn holes used for the J5 and J6 horns.
HORN_SCREW_DX = (8.0, 12.0)


def arm_horn(L, z0, t=1.6, two=False, hub=2.5):
    """Horn 1 canh (hoac 2 canh) MG90S, tam o goc, canh huong +X. `hub`: hub length below the arm."""
    h = zcyl(0, 0, z0, z0 + t, 3.6)
    h = h.union(cq.Workplane("XY").slot2D(L + 3.0 if not two else 2 * L, 5.0, 0)
                .extrude(t).translate(((L + 3.0) / 2 - 1.5 if not two else 0, 0, z0)))
    h = h.union(zcyl(0, 0, z0 - hub, z0, 2.9))
    return h.cut(zcyl(0, 0, z0 - hub - 0.5, z0 + t + 1, 1.0))


def screw(d, L, head="pan"):
    """Vit trong he cuc bo: mat duoi dau vit o z = 0, than vit di ve -Z dai L."""
    if head == "flat":                      # vit go dau bang (con)
        hd = cq.Workplane("XY").circle(d * 0.9).workplane(offset=-d * 0.6).circle(d * 0.45).loft()
        s = hd.union(zcyl(0, 0, -L, -d * 0.6 + 0.01, d * 0.45))
        s = s.union(cq.Workplane("XY").circle(d * 0.9).extrude(0.01))
        return s.cut(box(-d * 0.9, d * 0.9, -0.2 * d, 0.2 * d, -0.5 * d, 0.1)).translate((0, 0, 0))
    hr, hh = d * 0.95, d * 0.65
    s = zcyl(0, 0, 0, hh, hr).faces(">Z").edges().fillet(hh * 0.6)
    s = s.union(zcyl(0, 0, -L, 0.01, d * 0.5))
    s = s.cut(box(-hr, hr, -0.17 * d, 0.17 * d, hh * 0.45, hh + 1))
    s = s.cut(box(-0.17 * d, 0.17 * d, -hr, hr, hh * 0.45, hh + 1))
    return s


def washer(d):
    return zcyl(0, 0, 0, d * 0.2, d * 1.05).cut(zcyl(0, 0, -1, 2, d * 0.55))


def pin(L):
    return zcyl(0, 0, -L, 0, 0.5)          # kep giay thep ~1 mm


LAST_DIR = [None]


def place_axis(T, p, direction, roll=None):
    """Dat mot vat (truc cuc bo +Z = huong NGUOC chieu vit di vao) vao diem p, vit di theo 'direction'."""
    z = -unit(direction)
    LAST_DIR[0] = unit(direction)
    ref = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = unit(np.cross(ref, z)) if roll is None else unit(roll - (roll @ z) * z)
    y = np.cross(z, x)
    return frame_apply(T, np.stack([x, y, z], 1), np.asarray(p, float))


# ----------------------------------------------------------------- toa do do tu STL (he lap rap)
J1_HOLES_TOP = np.array([[32.07, -74.11, -81.12], [26.55, -74.11, -89.46],
                         [66.58, -74.11, -115.95], [72.10, -74.11, -107.61]])
BASE_FLANGE = np.array([[51.74, -40.11, -146.78], [94.68, -40.11, -81.91],
                        [29.81, -40.11, -38.98], [-13.12, -40.11, -103.84]])
WAIST_HORN_HOLES_TOP = np.array([[33.63, -96.88, -94.10], [47.93, -96.88, -91.66]])
WAIST_HUB = np.array([40.78, -92.88, -92.88])          # mat duoi dia Waist, tam truc J1
ARM01_LO = dict(c_out=np.array([55.03, -133.56, -94.72]), c_in=np.array([54.03, -133.56, -88.80]),
                holes_out=np.array([[53.62, -140.67, -94.96], [56.44, -126.45, -94.48]]))
ARM01_HI = dict(c_out=np.array([31.72, -251.21, -98.68]), c_in=np.array([30.72, -251.21, -92.77]),
                holes_out=np.array([[30.31, -258.32, -98.92], [33.13, -244.10, -98.44]]))
J4_HOLES_SEAT = np.array([[108.25, -260.23, -68.70], [106.58, -232.68, -68.99]])


def j1_frame():
    c1 = J1_HOLES_TOP[:2].mean(0)
    c2 = J1_HOLES_TOP[2:].mean(0)
    o = (c1 + c2) / 2
    x = unit(c1 - c2)                        # truc ra nam ve phia cap lo 1 (gan tam Waist)
    if (WAIST_HUB - o) @ x < 0:
        x = -x
    z = UPW
    y = np.cross(z, x)
    return np.stack([x, y, z], 1), o


def covers_frame(spec):
    R, o = C.local_to_world(spec)
    return R, o


def build():
    P = {}   # ten -> dict(t=tris, col, grp)

    def add(name, T, col, kind="part", d=None):
        if kind == "screw" and d is None:
            d = LAST_DIR[0]
        P[name] = dict(t=np.asarray(T, float), col=col, kind=kind, d=d)

    # -- chi tiet in cua tac gia
    cols = {"Base": (0.32, 0.33, 0.37), "Waist": (0.95, 0.55, 0.15),
            "Arm01": (0.20, 0.50, 0.90), "Arm02": (0.25, 0.70, 0.35)}
    for k, f in F.AUTHOR.items():
        add(k, F.load_tris(os.path.join(F.STL_DIR, f)), cols[k])

    SV = (0.13, 0.13, 0.15)
    HORN = (0.96, 0.96, 0.96)
    M3C = (0.78, 0.80, 0.84)
    M2C = (0.55, 0.57, 0.62)
    PINC = (0.70, 0.72, 0.78)

    # -- tam go
    bmin = P["Base"]["t"].reshape(-1, 3)
    cx, cz = (bmin[:, 0].min() + bmin[:, 0].max()) / 2, (bmin[:, 2].min() + bmin[:, 2].max()) / 2
    yb = bmin[:, 1].max()
    board = box(cx - 100, cx + 100, yb, yb + 12, cz - 100, cz + 100)
    add("Board", tris(board, 0.5), (0.80, 0.65, 0.45))
    for i, p in enumerate(BASE_FLANGE):
        add(f"wood{i}", place_axis(tris(screw(3.0, 12, "flat")), p, -UPW), M3C, "screw")

    # -- J1
    R1, o1 = j1_frame()
    hz = float((WAIST_HUB - o1) @ UPW)
    add("servo_J1", frame_apply(tris(mg996r_body(10.25, 0.0, hz - 2.5)), R1, o1), SV)
    add("horn_J1", frame_apply(tris(round_horn(10.25, hz)), R1, o1), HORN)
    add("cscrew_J1", place_axis(tris(screw(3.0, 6)), frame_apply(np.array([[10.25, 0, hz]]), R1, o1)[0],
                                -UPW), M3C, "screw")
    for i, h in enumerate(J1_HOLES_TOP):
        add(f"wt_J1_{i}", place_axis(tris(washer(3.0)), h + 2.5 * UPW, -UPW), M3C, "screw")
        add(f"s_J1_{i}", place_axis(tris(screw(2.5, 8)), h + 3.1 * UPW, -UPW), M3C, "screw")
    for i, h in enumerate(WAIST_HORN_HOLES_TOP):
        add(f"w_J1_{i}", place_axis(tris(washer(2.0)), h, -UPW), M3C, "screw")
        add(f"s_hJ1_{i}", place_axis(tris(screw(2.0, 8)), h + 0.4 * UPW, -UPW), M2C, "screw")

    # -- J2, J3 (MG996R + vo boc)
    for J, spec, cover, arm in (("J2", C.J2, C.cover_j2(), ARM01_LO), ("J3", C.J3, C.cover_j3(), ARM01_HI)):
        R, o = covers_frame(spec)
        sx = 10.25 if J == "J2" else -10.25
        hz = float((arm["c_in"] - o) @ R[:, 2])
        add(f"servo_{J}", frame_apply(tris(mg996r_body(sx, -2.5, hz - 2.5)), R, o), SV)
        add(f"cover_{J}", frame_apply(tris(cover), R, o), (0.93, 0.93, 0.95))
        add(f"horn_{J}", frame_apply(tris(round_horn(sx, hz)), R, o), HORN)
        add(f"cscrew_{J}", place_axis(tris(screw(3.0, 6)),
                                      frame_apply(np.array([[sx, 0, hz]]), R, o)[0], -R[:, 2]),
            M3C, "screw")
        k = 0
        for hx in (-24.0, 24.0):
            flange = (J == "J2") or hx < 0
            zh = -4.5 if flange else -2.5
            for hy in (-5.0, 5.0):
                p = frame_apply(np.array([[hx, hy, zh]]), R, o)[0]
                add(f"wt_{J}_{k}", place_axis(tris(washer(3.0)), p, R[:, 2]), M3C, "screw")
                add(f"s_{J}_{k}", place_axis(tris(screw(2.5, 10)), p - 0.6 * R[:, 2], R[:, 2]), M3C, "screw")
                k += 1
        for i, h in enumerate(arm["holes_out"]):
            d = unit(arm["c_in"] - arm["c_out"])
            add(f"w_{J}_{i}", place_axis(tris(washer(2.0)), h, d), M3C, "screw")
            add(f"s_h{J}_{i}", place_axis(tris(screw(2.0, 10)), h - 0.4 * d, d), M2C, "screw")

    # -- J4 (MG90S trong Arm 02)
    add("servo_J4", F.tris_of(F.j4_dummy(), 0.08), SV)
    for i, h in enumerate(J4_HOLES_SEAT):
        add(f"s_J4_{i}", place_axis(tris(screw(2.0, 10)), h - 2.5 * F.U, F.U), M2C, "screw")

    # -- co tay: tinh trong he co tay roi dua ra the gioi
    RW, OW = F.R_W, F.ORIGIN

    def wadd(name, T, col, kind="part"):
        add(name, frame_apply(T, RW, OW), col, kind, d=(RW @ LAST_DIR[0]) if kind == "screw" else None)

    def wscrew(name, d, L, p, direction, col):
        wadd(name, place_axis(tris(screw(d, L)), p, direction), col, "screw")

    ex, ez = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
    # horn J4: 2 canh cat ngan, nam trong mat phang YZ cua co tay (truc = X co tay)
    h4 = tris(arm_horn(9.5, -1.6, two=True))                 # truc +Z cuc bo, canh theo X
    h4 = h4[..., [2, 0, 1]]                                   # cuc bo (x,y,z) -> co tay (z->x, x->y, y->z)
    wadd("horn_J4", h4, HORN)
    wscrew("cscrew_J4", 2.0, 4, np.array([0.0, 0, 0]), -ex, M2C)
    for i, s in enumerate((-1, 1)):
        wscrew(f"s_hJ4_{i}", 2.0, 6, np.array([W.HUB_T, s * 8.25, 0.0]), -ex, M2C)
    wadd("W1_partA", tris(W.part_a()), (0.25, 0.50, 0.95))
    wadd("servo_J5", tris(W.place_j5_dummy()), SV)
    for i, hx in enumerate(W.J5_HOLES):
        wadd(f"wt2_J5_{i}", place_axis(tris(washer(2.0)), np.array([hx, 0, W.Z_J5_TAB + W.SV_TAB_T]), -ez),
             M3C, "screw")
        wscrew(f"s_J5_{i}", 1.6, 8, np.array([hx, 0, W.Z_J5_TAB + W.SV_TAB_T + 0.4]), -ez, M2C)
    # horn J5 (1 canh huong +X, full length) in the pocket under the upper arm of part B; its tip
    # pokes out through the window in the cross bar. The hub is drawn J5_STACK_EXTRA longer so that the
    # horn still meets the spline in the picture (the real cause of the extra height is not measured).
    wadd("horn_J5", tris(arm_horn(16, W.Z_UP_BOT, hub=2.5 + W.J5_STACK_EXTRA).translate((W.A_J5, 0, 0))), HORN)
    # 2 x M2 x 6 + M2 washer from the top, through the radial slot, into 2 horn holes
    for i, dx in enumerate(HORN_SCREW_DX):
        wadd(f"wh_J5_{i}", place_axis(tris(washer(2.0)), np.array([W.A_J5 + dx, 0, W.Z_UP_TOP]), -ez), M3C, "screw")
        wscrew(f"s_hJ5_{i}", 2.0, 6, np.array([W.A_J5 + dx, 0, W.Z_UP_TOP + 0.4]), -ez, M2C)
    wadd("W2_partB", tris(W.part_b()), (1.0, 0.60, 0.15))
    wscrew("cscrew_J5", 2.0, 4, np.array([W.A_J5, 0, W.Z_UP_BOT + W.HORN_T]), -ez, M2C)
    wadd("w_pivot", place_axis(tris(washer(2.5)), np.array([W.A_J5, 0, W.Z_DECK_BOT]), ez), M3C, "screw")
    wscrew("s_pivot", 2.5, 8, np.array([W.A_J5, 0, W.Z_DECK_BOT - 0.5]), ez, M3C)
    wadd("servo_J6", tris(W.place_j6_dummy()), SV)
    for i, hy in enumerate(W.J6_HOLES):
        wadd(f"wt2_J6_{i}", place_axis(tris(washer(2.0)), np.array([W.XG, hy, W.Z_DECK_TOP + W.SV_TAB_T]), -ez),
             M3C, "screw")
        wscrew(f"s_J6_{i}", 2.0, 8, np.array([W.XG, hy, W.Z_DECK_TOP + W.SV_TAB_T + 0.4]), -ez, M2C)
    g = W.place_gripper(10.0)
    psi = math.radians(W.PSI_REF - 10.0)
    ylink = W.GCD / 2
    for i, sy in enumerate((1, -1)):
        wadd(f"pin_post{i}", place_axis(tris(pin(10)), np.array([W.LINK_FX, sy * ylink, W.Z_LINK_TOP + 0.5]), -ez),
             PINC, "screw")
    wadd("W5a", tris(g["W5_thanh_noi_a"]), (0.90, 0.80, 0.25))
    wadd("W5b", tris(g["W5_thanh_noi_b"]), (0.90, 0.80, 0.25))
    wadd("W4", tris(g["W4_banh_rang_tay_quay_bi_dong"]), (0.95, 0.85, 0.20))
    wadd("w_idler", place_axis(tris(washer(2.5)), np.array([W.IDLER_X, W.IDLER_Y, W.Z_GEAR_TOP]), -ez),
         M3C, "screw")
    wscrew("s_idler", 2.5, 16, np.array([W.IDLER_X, W.IDLER_Y, W.Z_GEAR_TOP + 0.5]), -ez, M3C)
    # horn J6 duoi banh rang chu dong, canh theo huong tay quay
    hj6 = arm_horn(14, W.Z_GEAR_BOT).rotate((0, 0, 0), (0, 0, 1), 90 - math.degrees(psi)).translate(
        (W.XG, ylink, 0))
    wadd("horn_J6", tris(hj6), HORN)
    cdir = np.array([math.sin(psi), math.cos(psi), 0])
    # 2 x M2 x 6 from the top face of W3, through the slot, into 2 horn holes (tips end flush with the horn)
    for i, r in enumerate(HORN_SCREW_DX):
        p = np.array([W.XG, ylink, W.Z_GEAR_TOP]) + r * cdir
        wscrew(f"s_hJ6_{i}", 2.0, 6, p, -ez, M2C)
    wadd("W3", tris(g["W3_banh_rang_tay_quay_chu_dong"]), (0.95, 0.85, 0.20))
    wscrew("cscrew_J6", 2.0, 4, np.array([W.XG, ylink, W.Z_GEAR_TOP]), -ez, M2C)
    wadd("W6a", tris(g["W6_ngam_a"]), (0.30, 0.80, 0.35))
    wadd("W6b", tris(g["W6_ngam_b"]), (0.30, 0.80, 0.35))
    for i, sy in enumerate((1, -1)):
        rear = np.array([W.XG + W.CRANK_L * math.sin(psi), sy * (ylink + W.CRANK_L * math.cos(psi)), W.Z_JAW_TOP])
        front = rear + np.array([W.LINK_D, 0, 0])
        wadd(f"pin_rear{i}", place_axis(tris(pin(12)), rear, -ez), PINC, "screw")
        wadd(f"pin_front{i}", place_axis(tris(pin(17)), front, -ez), PINC, "screw")
    return P


if __name__ == "__main__":
    import time
    t = time.time()
    P = build()
    print(len(P), "chi tiet", round(time.time() - t, 1), "s")
    np.savez_compressed(os.path.join(W.OUT, "manual_parts.npz"),
                        **{k: v["t"].astype(np.float32) for k, v in P.items()})
