"""Vo boc servo MG996R o vai (J2) va khuyu (J3) - de che motor cho tham my.
Servo J1 da nam kin trong vong de (Base). J4 nam trong Arm 02. J5, J6 khong boc de co tay nhe.

He toa do dung de do (tu STL cua tac gia, xem full_arm_assembly.py):
  a = doc truc khop (vai, khuyu song song nhau), f = huong ngang ve phia truoc, u = huong len.
  O ca J2 (trong Waist) va J3 (trong Arm 02): mat tua tai servo o a = 80.41, than servo thò ra phia a nho.
He toa do cuc bo cua moi vo: goc = tam than servo tren mat tua tai, x doc than servo, y ngang than,
z doc truc khop (z < 0 la phia than servo thò ra).
Chay: python covers_cad.py -> xuat STL/STEP vao ./out"""
import os, math
import numpy as np
import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- MG996R (datasheet)
M_L, M_W = 40.7, 19.7        # than
M_TAB_L  = 53.6              # dai tong 2 tai
M_TAB_Z  = 26.6              # day -> mat duoi tai
M_TAB_T  = 2.5               # day tai (uoc luong)
M_CASE   = 36.6              # day -> mat tren vo
M_HORN   = 47.6              # day -> dinh horn
M_HOLE_X = 24.0              # lo tai cach tam than (do tu Waist/Arm 02: 2 cap lo cach nhau 48)
M_HOLE_Y = 5.0               # 2 lo tren 1 tai cach nhau 10

# ---------------------------------------------------------------- vo
CLR   = 0.5                  # khe ho quanh than servo
WALL  = 1.4                  # day vo (mong cho nhe)
FL_T  = 2.0                  # day bich ep duoi tai servo
Z_TAB_BOT = -M_TAB_T                         # mat duoi tai (mat tren bich)
Z_BODY_BOT = Z_TAB_BOT - M_TAB_Z             # day servo
HX = M_L / 2 + CLR + WALL                    # nua dai ngoai vo
HY = M_W / 2 + CLR + WALL                    # nua rong ngoai vo
Z_OUT_BOT = Z_BODY_BOT - CLR - WALL

# vi tri 2 servo trong he (f, u) - do tu STL
SEAT_A = 80.41
J2 = dict(c=(31.3, 126.1), ang=45.0, wire=-1)     # truc ra J2 lech ve +x -> day ra o dau -x
J3 = dict(c=(24.95, 250.8), ang=-3.58, wire=+1)   # truc ra J3 lech ve -x -> day ra o dau +x


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cap(z_top, wire_end):
    """Vo hop bo tron, mo o phia z_top, kin o day."""
    outer = box(-HX, HX, -HY, HY, Z_OUT_BOT, z_top).edges("|Z").fillet(5.0).faces("<Z").edges().fillet(3.0)
    inner = box(-HX + WALL, HX - WALL, -HY + WALL, HY - WALL, Z_OUT_BOT + WALL, z_top + 1).edges("|Z").fillet(3.6)
    c = outer.cut(inner)
    # khe ra day servo o dau than (sat day)
    xs = wire_end * HX
    c = c.cut(box(xs - 3, xs + 3, -4.5, 4.5, Z_OUT_BOT + WALL, Z_BODY_BOT + 8.0))
    # khe thoat nhiet 2 ben hong
    for xv in (-12, -4, 4, 12):
        c = c.cut(box(xv - 1.0, xv + 1.0, -HY - 1, HY + 1, Z_BODY_BOT + 6, Z_TAB_BOT - 8))
    return c


def flange(x_sign_list):
    """Bich ep duoi tai servo, bat chung 2 vit tai (vit dai hon vit zin ~2 mm)."""
    f = None
    for s in x_sign_list:
        x0, x1 = sorted((s * M_L / 2, s * M_TAB_L / 2))
        p = box(x0 - 1.0, x1, -M_W / 2, M_W / 2, Z_TAB_BOT - FL_T, Z_TAB_BOT).edges("|Z").fillet(1.5)
        for hy in (-M_HOLE_Y, M_HOLE_Y):
            p = p.cut(cq.Workplane("XY").circle(1.7).extrude(10).translate((s * M_HOLE_X, hy, Z_TAB_BOT - 5)))
        f = p if f is None else f.union(p)
    return f


def cover_j2():
    c = cap(Z_TAB_BOT, J2["wire"]).union(flange((-1, 1)))
    return c.cut(box(-M_L / 2 - CLR, M_L / 2 + CLR, -M_W / 2 - CLR, M_W / 2 + CLR, Z_BODY_BOT - CLR, 5))


def cover_j3():
    # Arm 02 co san vach che tu a = 72.4 (z = -8.0) o phia +x -> phan chinh dung o z = -8.2,
    # rieng doan dau -x (phia khuyu, cho vach Arm 02 de ho) keo len sat tai va co bich bat vit.
    z_main = 72.2 - SEAT_A
    c = cap(z_main, J3["wire"])
    nose = (box(-HX, -6.0, -HY, HY, z_main - 3, Z_TAB_BOT).edges("|Z").fillet(2.0)
            .cut(box(-HX + WALL, -6.0 + 1, -HY + WALL, HY - WALL, z_main - 4, Z_TAB_BOT + 1)))
    nose = nose.cut(box(-6.0 - WALL, -6.0 + 1, -HY + WALL, HY - WALL, z_main - 4, Z_TAB_BOT + 1))
    c = c.union(nose).union(flange((-1,)))
    return c.cut(box(-M_L / 2 - CLR, M_L / 2 + CLR, -M_W / 2 - CLR, M_W / 2 + CLR, Z_BODY_BOT - CLR, 5))


def mg996r_dummy():
    """Servo MG996R gia trong he cuc bo cua vo (de kiem tra va xem)."""
    body = box(-M_L / 2, M_L / 2, -M_W / 2, M_W / 2, Z_BODY_BOT, Z_BODY_BOT + M_CASE)
    tabs = box(-M_TAB_L / 2, M_TAB_L / 2, -M_W / 2, M_W / 2, Z_TAB_BOT, 0)
    return body.union(tabs)


# ---------------------------------------------------------------- dat vao he lap rap cua tac gia
NS = np.array([0.1679, 0.0, -0.9858]); NS /= np.linalg.norm(NS)
UP = np.array([0.0, -1.0, 0.0])
FW = np.cross(UP, NS)


def local_to_world(spec):
    """Ma tran 3x4 (R | t) dua he cuc bo cua vo -> he lap rap cua tac gia."""
    t = math.radians(spec["ang"])
    d = np.array([math.cos(t), math.sin(t)])     # (f, u)
    w = np.array([-math.sin(t), math.cos(t)])
    X = d[0] * FW + d[1] * UP
    Y = w[0] * FW + w[1] * UP
    Z = NS
    if np.linalg.det(np.stack([X, Y, Z], 1)) < 0:
        Y = -Y                                   # vo doi xung theo y nen dao y khong doi hinh
    org = spec["c"][0] * FW + SEAT_A * NS + spec["c"][1] * UP
    return np.stack([X, Y, Z], 1), org


def place(wp, spec):
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    R, o = local_to_world(spec)
    tr = gp_Trsf()
    tr.SetValues(*[float(v) for v in (R[0, 0], R[0, 1], R[0, 2], o[0], R[1, 0], R[1, 1], R[1, 2], o[1],
                                      R[2, 0], R[2, 1], R[2, 2], o[2])])
    return cq.Workplane().add(cq.Shape.cast(BRepBuilderAPI_Transform(wp.val().wrapped, tr, True).Shape()))


if __name__ == "__main__":
    RHO = 1.24e-3 * 0.9
    parts = {"C1_vo_servo_vai_J2": cover_j2(), "C2_vo_servo_khuyu_J3": cover_j3()}
    for n, p in parts.items():
        cq.exporters.export(p, os.path.join(OUT, n + ".stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(p, os.path.join(OUT, n + ".step"))
        bb = p.val().BoundingBox()
        print(f"{n}: {p.val().Volume()/1000:.2f} cm3 ~ {p.val().Volume()*RHO:.1f} g, "
              f"bbox {[round(v, 1) for v in (bb.xlen, bb.ylen, bb.zlen)]}")
    d = mg996r_dummy()
    for n, c in (("J2", cover_j2()), ("J3", cover_j3())):
        v = c.intersect(d).val().Volume()
        print(f"vo {n} giao servo MG996R: {v:.2f} mm3")
