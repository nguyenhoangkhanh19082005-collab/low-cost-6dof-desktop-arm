"""
Cum co tay 3 bac (J5 gap co tay + J6 kep) cho canh tay robot 6 bac.
Lap vao horn cua servo J4 (MG90S nam san o dau Arm 02 cua tac gia, truc doc theo cang tay).

He toa do (mm):
  X  = huong ra phia truoc, doc truc J4 (truc xoay co tay). x = 0 la mat tren horn J4.
  Z  = truc J5 khi J4 o goc 0.
  Y  = ngang.
  Mat phang ngon kep nam tren z = 0, tuc la di qua truc J4.

Chay:  python wrist_cad.py      -> xuat STL + STEP vao thu muc ./out
Neu do thuc te servo khac so lieu ben duoi, sua o muc "THONG SO SERVO" roi chay lai.
"""
import math, os
import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)

# ----------------------------------------------------------------- THONG SO SERVO
# MG90S - theo datasheet MG90S cua nguoi dung (22.5 x 12 x 35.5 mm, tai 32.5 mm, day -> mat duoi tai 21 mm,
# day -> dinh horn 35.5 mm). Doi chieu voi hoc J4 trong Arm 02 cua tac gia: mat tai -> dinh horn ~11.8 mm (khop).
SV_L       = 22.8   # dai than (datasheet 22.5, de 22.8 cho hoc rong hon chut)
SV_W       = 12.2   # rong than (datasheet 12)
SV_H       = 27.7   # cao than (khong tinh u banh rang) ~ mat tren tai + 4.2
SV_BUMP    = 30.8   # cao toi dinh u banh rang
SV_TAB_Z   = 21.0   # tu day servo toi MAT DUOI tai bat vit (datasheet 21)
SV_TAB_T   = 2.5    # day tai
SV_TAB_L   = 32.5   # dai tong 2 tai (datasheet 32.5)
SV_HOLE_P  = 27.7   # khoang cach 2 lo vit tren tai (do tu Arm 02 cua tac gia: 27.65)
SV_SPLINE  = 34.5   # tu day servo toi dinh truc ra (spline) -> dinh horn = 35.5 (datasheet)
SV_SH_OFF  = 6.0    # tam truc ra cach dau than gan nhat
HORN_UP    = 1.0    # mat tren horn cao hon dinh spline
HORN_T     = 1.6    # do sau hoc am horn
# Extra height of the J5 stack (Part A pivot boss -> J5 horn) found on the real arm: the first printed
# Part B was too short between its two arms and bent when fitted. Not measured yet, 3 mm assumed;
# any slack left is taken up with M2.5 washers on the lower pivot. Re-measure and set the real value.
J5_STACK_EXTRA = 3.0
CLR        = 0.25   # khe ho lap ghep

# ----------------------------------------------------------------- SCREW HOLE COMPENSATION (Part B, W3)
# Measured on the user's first print: vertical holes come out 0.15-0.45 mm smaller than drawn
# (drawn 2.5 -> 2.05-2.35, drawn 1.6 -> 1.2-1.55). Holes are therefore drawn HOLE_COMP larger than the
# diameter wanted after printing. Only the parts being reprinted use these radii.
HOLE_COMP     = 0.30
def _printed(d):
    """Radius to draw so that the printed hole is about `d` mm in diameter."""
    return (d + HOLE_COMP) / 2
R_M2_CLEAR    = _printed(2.5)    # M2 passes freely
R_M25_CLEAR   = _printed(2.8)    # M2.5 passes freely, still a snug pivot
R_M2_TAP      = _printed(1.65)   # M2 cuts its own thread in plastic
R_M25_TAP     = _printed(2.2)    # M2.5 cuts its own thread in plastic
LEAD_IN       = 0.4              # 45 deg chamfer at the hole mouth: guides the tip, absorbs elephant foot

# ----------------------------------------------------------------- KICH THUOC CHINH
T_PLATE  = 3.0          # day cac tam chiu luc
T_UP     = 4.0          # day tay tren part B: hoc horn 1.6 + 2.4 mm nhua cho vit horn
A_J5     = 25.5         # khoang cach mat horn J4 -> truc J5
Z0       = -13.5        # day servo J5 (de mat phang ngon kep nam tren z = 0)
FLOOR_T  = 3.0
BOSS_H   = 2.0          # boss chan duoi lam mat tua cho tay duoi cua B
R_SWEEP  = 14.0         # ban kinh trong cua thanh ngang B (phai > goc xa nhat cua A)
XB_T     = 2.5          # day thanh ngang B
ARM_W    = 16.0         # be rong tay tren / tay duoi cua B

# banh rang kep
GM, GZ   = 1.25, 14     # module, so rang
GT       = 6.0          # day banh rang = day ngon
GCD      = GM * GZ      # khoang cach tam 2 banh rang = 17.5
XG       = 53.0         # vi tri X cua 2 truc banh rang

# kep NGAM SONG SONG (co cau hinh binh hanh): moi ben 1 tay quay (lien banh rang) + 1 thanh noi phia truoc,
# ngam kep noi dau 2 thanh -> ngam chi tinh tien, mat kep LUON song song.
CRANK_L  = 24.0         # tam banh rang -> chot ngam (= chieu dai thanh noi)
LINK_D   = 12.0         # khoang cach doc X giua truc banh rang va truc thanh noi truoc
PSI_REF  = 40.0         # goc tay quay o tu the lap (do tu huong ra ngoai, quay ve phia truoc)
PSI_CLOSE = 75.0        # goc tay quay khi 2 mat kep cham nhau
PIN_FIX  = 0.85         # ban kinh lo chot co dinh (chot = soi nhua 1.75 mm hoac vit M2, ep chat)
PIN_MOV  = 1.05         # ban kinh lo chot quay
BOSS_R   = 3.5          # ban kinh dau thanh quanh chot
LINK_T   = 4.0          # day thanh noi truoc
JAW_T    = 5.0          # day lop ngam (nam tren banh rang)
PAD_X0, PAD_X1 = LINK_D + 5.0, LINK_D + 27.0   # mat kep (tinh tu chot ngam sau), dai 22 mm
PAD_T    = 3.0
P_IN     = GCD / 2 + CRANK_L * math.cos(math.radians(PSI_CLOSE))   # mat kep lui vao trong so voi chot
LINK_FX  = XG + LINK_D  # truc thanh noi truoc

# cao do (tinh tu cac thong so tren)
Z_FLOOR_TOP = Z0
Z_FLOOR_BOT = Z0 - FLOOR_T
Z_BOSS_BOT  = Z_FLOOR_BOT - BOSS_H
Z_DECK_TOP  = Z_BOSS_BOT
Z_DECK_BOT  = Z_DECK_TOP - T_PLATE
Z_J5_TAB    = Z0 + SV_TAB_Z
Z_J5_HORN   = Z0 + SV_SPLINE + HORN_UP + J5_STACK_EXTRA
Z_UP_BOT    = Z_J5_HORN - HORN_T
Z_UP_TOP    = Z_UP_BOT + T_UP
Z_J6_BOT    = Z_DECK_TOP - SV_TAB_Z
Z_J6_HORN   = Z_J6_BOT + SV_SPLINE + HORN_UP
Z_GEAR_BOT  = Z_J6_HORN - HORN_T
Z_GEAR_TOP  = Z_GEAR_BOT + GT
Z_LINK_TOP  = Z_GEAR_BOT - 0.5
Z_LINK_BOT  = Z_LINK_TOP - LINK_T
Z_JAW_BOT   = Z_GEAR_TOP + 0.5
Z_JAW_TOP   = Z_JAW_BOT + JAW_T


def box(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def cyl(x, y, z0, z1, r):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def lead_in(x, y, z, r, up):
    """45 deg conical lead-in to cut at a hole mouth at height z. up=True: the mouth faces +Z."""
    c = (cq.Workplane("XY").circle(r).workplane(offset=LEAD_IN).circle(r + LEAD_IN).loft())
    return c.translate((x, y, z - LEAD_IN)) if up else c.mirror("XY").translate((x, y, z + LEAD_IN))


def radial_slot(z0, z1):
    """Through slot along +X from the horn axis: M2 passes at any horn hole between R0 and R1."""
    r = R_M2_CLEAR
    return (box(HORN_SLOT_R0, HORN_SLOT_R1, -r, r, z0, z1)
            .union(cyl(HORN_SLOT_R0, 0, z0, z1, r)).union(cyl(HORN_SLOT_R1, 0, z0, z1, r)))


def prism_xz(pts, y0, y1):
    """Lang tru: da giac ve tren mat phang XZ, keo tu y0 den y1."""
    s = cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0)
    return s.translate((0, y0 - s.val().BoundingBox().ymin, 0))


def cyl_x(x0, x1, y, z, r):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


# ================================================================= PART A
# Gia do servo J5, bat vao horn J4.
J5_BODY_X0 = A_J5 - (SV_L - SV_SH_OFF)      # dau sau than servo J5
J5_BODY_X1 = A_J5 + SV_SH_OFF               # dau truoc
J5_TAB_X0  = J5_BODY_X0 - (SV_TAB_L - SV_L) / 2
J5_TAB_X1  = J5_BODY_X1 + (SV_TAB_L - SV_L) / 2
J5_CX      = (J5_BODY_X0 + J5_BODY_X1) / 2
J5_HOLES   = (J5_CX - SV_HOLE_P / 2, J5_CX + SV_HOLE_P / 2)
HW         = SV_W / 2 + CLR                 # nua be rong vung servo

# Dau Arm 02 cua tac gia (do lai theo dung truc nghieng cua Arm 02): mat tren dau Arm 02 thap hon
# dinh horn J4 ~2 mm o moi ban kinh -> dia tron HUB_R quay tu do. Giu dang dia tron cho gon.
HUB_T   = 3.0
HUB_R   = 12.5
PLATE_T = 2.5           # tam lon phia truoc dia
PLATE_HALF_W = 13.0
DISC_T  = HUB_T + PLATE_T


def part_a():
    hub = cyl_x(0, HUB_T, 0, 0, HUB_R)
    plate = (cq.Workplane("YZ").center(0, (Z_FLOOR_BOT + 12.0) / 2)
             .rect(2 * PLATE_HALF_W, 12.0 - Z_FLOOR_BOT).extrude(PLATE_T)
             .edges("|X").fillet(4).translate((HUB_T, 0, 0)))
    a = hub.union(plate)
    # khoet cho tai sau cua servo J5 an vao tam lon
    a = a.cut(box(HUB_T, DISC_T + 1, -HW, HW, Z_J5_TAB, Z_J5_TAB + SV_TAB_T + 0.4))
    # san (floor) noi tam lung -> cot truoc
    a = a.union(box(HUB_T, J5_TAB_X1, -HW - 1.6, HW + 1.6, Z_FLOOR_BOT, Z_FLOOR_TOP))
    # dem tai sau (de cho cap servo chay ben duoi)
    a = a.union(box(HUB_T, J5_BODY_X0 - CLR, -HW, HW, Z_J5_TAB - 5, Z_J5_TAB))
    # cot truoc + dem tai truoc
    a = a.union(box(J5_BODY_X1 + CLR, J5_TAB_X1, -HW, HW, Z_FLOOR_BOT, Z_J5_TAB))
    # gan tang cung giua tam lung va san
    for y0 in (-HW - 1.6, HW):
        a = a.union(prism_xz([(DISC_T, Z_FLOOR_TOP), (DISC_T + 8, Z_FLOOR_TOP),
                              (DISC_T, Z_FLOOR_TOP + 8)], y0, y0 + 1.6))
    # boss duoi lam mat tua
    a = a.union(cyl(A_J5, 0, Z_BOSS_BOT, Z_FLOOR_BOT, 4.0))
    a = a.union(cyl(A_J5, 0, Z_FLOOR_BOT, Z_FLOOR_TOP, 5.0))
    # lo vit M3 tu taro (chot xoay J5 phia duoi)
    a = a.cut(cyl(A_J5, 0, Z_BOSS_BOT - 1, Z_FLOOR_TOP + 1, 1.25))
    # lo moi vit tai servo (vit M2 tu taro di kem servo)
    for hx in J5_HOLES:
        a = a.cut(cyl(hx, 0, Z_J5_TAB - 8, Z_J5_TAB + 1, 0.8))
    # mat sau dia: hoc am horn J4 (horn 2 canh CAT NGAN con <= 22 mm, nam theo truc Y)
    a = a.cut(box(-1, HORN_T, -HUB_R - 1, HUB_R + 1, -3.4, 3.4))
    a = a.cut(cyl_x(-1, HORN_T, 0, 0, 4.0))
    # ranh vit bat horn (vit M2 xuyen tu truoc ra sau, an vao lo horn o r = 6..10.5)
    for s in (-1, 1):
        sl = (cq.Workplane("YZ").center(s * 8.25, 0).slot2D(6.8, 2.3, 0)
              .extrude(HUB_T + 2).translate((-1, 0, 0)))
        a = a.cut(sl)
        # tam lon phia truoc: ranh rong hon cho dau vit di vao -> chi can vit M2 x 6
        cb = (cq.Workplane("YZ").center(s * 8.25, 0).slot2D(8.0, 4.6, 0)
              .extrude(PLATE_T + 2).translate((HUB_T, 0, 0)))
        a = a.cut(cb)
    # lo giua (vit tam horn) - vit tam lap TRUOC khi gan part A
    a = a.cut(cyl_x(-1, DISC_T + 1, 0, 0, 2.6))
    return a


# ================================================================= PART B
X_XB0 = A_J5 + R_SWEEP
X_XB1 = X_XB0 + XB_T

# servo J6 nam ngang (than doc theo +Y), truc tai (XG, +GCD/2)
J6_SX, J6_SY = XG, GCD / 2
J6_Y0 = J6_SY - SV_SH_OFF
J6_Y1 = J6_Y0 + SV_L
J6_TAB_Y0 = J6_Y0 - (SV_TAB_L - SV_L) / 2
J6_TAB_Y1 = J6_Y1 + (SV_TAB_L - SV_L) / 2
J6_CY = (J6_Y0 + J6_Y1) / 2
J6_HOLES = (J6_CY - SV_HOLE_P / 2, J6_CY + SV_HOLE_P / 2)
IDLER_X, IDLER_Y = XG, -GCD / 2

DECK_X1 = XG + SV_W / 2 + 3.0
DECK_Y0 = IDLER_Y - 5.5
DECK_Y1 = J6_TAB_Y1 + 1.0


HORN_SLOT_R0, HORN_SLOT_R1 = 6.0, 13.0      # horn hole radii reachable through the J5 / J6 screw slots


def arm_plate(z0, z1):
    p = cyl(A_J5, 0, z0, z1, ARM_W / 2)
    return p.union(box(A_J5, X_XB1, -ARM_W / 2, ARM_W / 2, z0, z1))


def part_b():
    up = arm_plate(Z_UP_BOT, Z_UP_TOP)
    # hoc am horn 1 canh (huong +X) o mat duoi tay tren
    up = up.cut(cyl(A_J5, 0, Z_UP_BOT - 1, Z_UP_BOT + HORN_T, 4.0))
    up = up.cut(box(A_J5, A_J5 + 19, -3.3, 3.3, Z_UP_BOT - 1, Z_UP_BOT + HORN_T))
    up = up.cut(cyl(A_J5, 0, Z_UP_BOT - 1, Z_UP_TOP + 1, 2.6))   # lo luon tua vit
    # radial slot for the 2 horn screws (M2 from the top into any 2 horn holes at r = 6..13 mm)
    up = up.cut(radial_slot(Z_UP_BOT - 1, Z_UP_TOP + 1).translate((A_J5, 0, 0)))
    lo = arm_plate(Z_DECK_BOT, Z_DECK_TOP)
    lo = lo.cut(cyl(A_J5, 0, Z_DECK_BOT - 1, Z_DECK_TOP + 1, R_M25_CLEAR))  # J5 lower pivot
    lo = lo.cut(lead_in(A_J5, 0, Z_DECK_BOT, R_M25_CLEAR, up=False))
    xb = box(X_XB0, X_XB1, -ARM_W / 2, ARM_W / 2, Z_DECK_BOT, Z_UP_TOP)
    # vat goc thanh ngang de giam khoi luong
    xb = xb.cut(box(X_XB0 - 1, X_XB1 + 1, -4.5, 4.5, Z_DECK_TOP + 4, Z_UP_BOT - 4))
    deck = box(X_XB0, DECK_X1, DECK_Y0, DECK_Y1, Z_DECK_BOT, Z_DECK_TOP)
    deck = deck.edges("|Z").fillet(2.5)
    # mui deck do 2 cot truc thanh noi truoc
    nose = box(DECK_X1 - 4, LINK_FX + 5.5, -(GCD / 2 + 5.5), GCD / 2 + 5.5, Z_DECK_BOT, Z_DECK_TOP)
    deck = deck.union(nose.edges("|Z").fillet(3))
    b = up.union(lo).union(xb).union(deck)
    # window through the cross bar: a full-length horn arm (~17.5 mm) pokes out instead of being cut
    b = b.cut(box(A_J5, X_XB1 + 1, -3.3, 3.3, Z_UP_BOT - 0.5, Z_UP_BOT + HORN_T))
    # gan tang cung giua thanh ngang va tay tren / tay duoi (nam sat 2 mep ngoai)
    h = 6.0
    # tay tren: gan phia sau thanh ngang; deck: gan phia truoc (phia sau vuong san cua A khi J5 quay)
    for pts in ([(X_XB0, Z_UP_BOT), (X_XB0 - h, Z_UP_BOT), (X_XB0, Z_UP_BOT - h)],
                [(X_XB1, Z_DECK_TOP), (X_XB1 + 4.5, Z_DECK_TOP), (X_XB1, Z_DECK_TOP + 4.5)]):
        for y0 in (-ARM_W / 2, ARM_W / 2 - 1.8):
            b = b.union(prism_xz(pts, y0, y0 + 1.8))
    # lo luon than servo J6 (cam tu tren xuong, tai nam tren mat deck)
    b = b.cut(box(XG - SV_W / 2 - CLR, XG + SV_W / 2 + CLR, J6_Y0 - CLR, J6_Y1 + CLR,
                  Z_DECK_BOT - 1, Z_DECK_TOP + 1))
    for hy in J6_HOLES:
        b = b.cut(cyl(XG, hy, Z_DECK_BOT - 1, Z_DECK_TOP + 1, R_M2_TAP))
        b = b.cut(lead_in(XG, hy, Z_DECK_TOP, R_M2_TAP, up=True))
    # cot banh rang bi dong (idler)
    post = cyl(IDLER_X, IDLER_Y, Z_DECK_TOP, Z_GEAR_BOT - 0.5, 4.0)
    post = post.union(cyl(IDLER_X, IDLER_Y, Z_DECK_TOP, Z_DECK_TOP + 3, 5.5))
    b = b.union(post)
    b = b.cut(cyl(IDLER_X, IDLER_Y, Z_DECK_BOT - 1, Z_GEAR_BOT, R_M25_TAP))
    b = b.cut(lead_in(IDLER_X, IDLER_Y, Z_GEAR_BOT - 0.5, R_M25_TAP, up=True))
    # 2 cot truc thanh noi truoc
    for sy in (1, -1):
        fy = sy * GCD / 2
        b = b.union(cyl(LINK_FX, fy, Z_DECK_TOP, Z_LINK_BOT - 0.3, 3.5))
        b = b.union(cyl(LINK_FX, fy, Z_DECK_TOP, Z_DECK_TOP + 3, 5.0))
        b = b.cut(cyl(LINK_FX, fy, Z_DECK_TOP - 1, Z_LINK_BOT, PIN_FIX))
    # khoet giam khoi luong mui deck (giua 2 cot)
    b = b.cut(box(DECK_X1 + 1, LINK_FX + 1.5, -GCD / 2 + 5, GCD / 2 - 5, Z_DECK_BOT - 1, Z_DECK_TOP + 1)
              .edges("|Z").fillet(1.5))
    # khoet bot deck (giam khoi luong)
    b = b.cut(box(X_XB1 + 1.5, XG - SV_W / 2 - 2.5, -3.5, J6_TAB_Y1 - 4, Z_DECK_BOT - 1, Z_DECK_TOP + 1)
              .edges("|Z").fillet(1.5)) if (XG - SV_W / 2 - 2.5) - (X_XB1 + 1.5) > 3 else b
    return b


# ================================================================= BANH RANG + NGON KEP
def involute_gear_pts(m, z, pa_deg=20.0, backlash=0.15, n_inv=8):
    pa = math.radians(pa_deg)
    r = m * z / 2
    rb = r * math.cos(pa)
    ra = r + m
    rf = r - 1.25 * m
    inv = lambda a: math.tan(a) - a
    half_t = (math.pi * m / 2 - backlash) / (2 * r)      # nua goc be day rang tai vong chia
    def flank_angle(rr):
        rr = max(rr, rb)
        ar = math.acos(rb / rr)
        return half_t + inv(pa) - inv(ar)
    r_start = max(rf, rb)
    radii = [r_start + (ra - r_start) * i / n_inv for i in range(n_inv + 1)]
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        # chan rang (vong chan) -> suon trai -> dinh -> suon phai
        left = []
        if rf < rb:
            left.append((rf, c - flank_angle(rb)))
        for rr in radii:
            left.append((rr, c - flank_angle(rr)))
        right = [(rr, c + flank_angle(rr)) for rr in reversed(radii)]
        if rf < rb:
            right.append((rf, c + flank_angle(rb)))
        for rr, a in left + right:
            pts.append((rr * math.cos(a), rr * math.sin(a)))
    return pts


def _gear_profile(driven):
    pts = involute_gear_pts(GM, GZ)
    phase = (-math.pi / 2 if driven else math.pi / 2 + math.pi / GZ)  # rang an khop dung pha
    return [(x * math.cos(phase) - y * math.sin(phase), x * math.sin(phase) + y * math.cos(phase))
            for x, y in pts]


def _bar(L, w, t, r_hole0, r_hole1, boss=BOSS_R):
    """Thanh doc +X tu (0,0) toi (L,0), 2 dau tron ban kinh boss, z 0..t."""
    b = (cq.Workplane("XY").slot2D(L + 2 * boss, 2 * boss, 0).extrude(t).translate((L / 2, 0, 0)))
    b = b.cut(cyl(0, 0, -1, t + 1, r_hole0)).cut(cyl(L, 0, -1, t + 1, r_hole1))
    return b


def gear_crank(driven):
    """Banh rang + tay quay lien khoi. Goc toa do = tam banh rang, z 0..GT.
    O tu the lap (goc 0) tay quay huong PSI_REF do ve phia truoc tu huong ra ngoai."""
    g = cq.Workplane("XY").polyline(_gear_profile(driven)).close().extrude(GT)
    ang = 90.0 - PSI_REF if driven else -(90.0 - PSI_REF)
    crank = (cq.Workplane("XY").polyline([(0, -4.5), (CRANK_L, -BOSS_R), (CRANK_L, BOSS_R), (0, 4.5)]).close()
             .extrude(GT).union(cyl(CRANK_L, 0, 0, GT, BOSS_R)))
    crank = crank.cut(cyl(CRANK_L, 0, -1, GT + 1, PIN_MOV))
    f = g.union(crank.rotate((0, 0, 0), (0, 0, 1), ang))
    if driven:
        f = f.cut(cyl(0, 0, -1, GT + 1, 2.6))                                    # lo luon tua vit horn
        f = f.cut(cyl(0, 0, -1, HORN_T, 4.0))                                    # hoc hub horn
        f = f.cut(box(0, 19, -3.3, 3.3, -1, HORN_T)
                  .rotate((0, 0, 0), (0, 0, 1), ang))                            # hoc canh horn (doc tay quay)
        # slot for the 2 horn screws, M2 x 6 from the TOP face into the horn. From below, the heads would
        # sit in the front-link layer and hit the links once the jaw gap drops under ~8 mm.
        f = f.cut(radial_slot(-1, GT + 1).rotate((0, 0, 0), (0, 0, 1), ang))
    else:
        f = f.cut(cyl(0, 0, -1, GT + 1, 1.65))                                   # lo xoay M3
    return f


def front_link():
    """Thanh noi truoc (in 2 cai giong nhau). Doc +X, dai CRANK_L giua 2 lo."""
    return _bar(CRANK_L, 2 * BOSS_R, LINK_T, PIN_MOV, PIN_MOV)


def jaw(side=+1):
    """Ngam kep. Goc toa do = chot sau (noi tay quay), z = 0 o mat duoi lop ngam.
    side=+1: ngam ben +Y (mat kep huong -Y). side=-1: doi xung."""
    zb = Z_LINK_BOT - Z_JAW_BOT          # day mat kep keo xuong toi lop thanh noi (so am)
    bar = _bar(LINK_D, 2 * BOSS_R, JAW_T, PIN_FIX, PIN_FIX)
    web = (cq.Workplane("XY").polyline([(LINK_D, BOSS_R), (PAD_X0 + 4, BOSS_R), (PAD_X1, -P_IN + PAD_T),
                                        (PAD_X1, -P_IN), (PAD_X0, -P_IN), (LINK_D, -BOSS_R)]).close()
           .extrude(JAW_T))
    web = web.cut(cyl(LINK_D, 0, -1, JAW_T + 1, PIN_FIX))
    pad = box(PAD_X0, PAD_X1, -P_IN, -P_IN + PAD_T, zb, JAW_T)
    j = bar.union(web).union(pad)
    # khoet giam khoi luong tam noi
    j = j.cut(cq.Workplane("XY").polyline([(LINK_D + 5.5, -1.0), (LINK_D + 10.5, -1.0),
                                           (LINK_D + 19.0, -P_IN + PAD_T + 1.5), (LINK_D + 5.5, -P_IN + PAD_T + 1.5)])
              .close().extrude(JAW_T + 2).translate((0, 0, -1)).edges("|Z").fillet(1.0))
    # ranh nham doc tren mat kep (song song voi truc Z) de vat khong truot
    for i in range(7):
        xr = PAD_X0 + 2 + i * 3.0
        j = j.cut(box(xr, xr + 1.2, -P_IN - 1, -P_IN + 0.7, zb - 1, JAW_T + 1))
    if side < 0:
        j = j.mirror("XZ")
    return j


def gripper_state(open_deg=0.0):
    """open_deg > 0: mo, < 0: dong (goc quay servo J6 tinh tu tu the lap).
    Tra ve goc tay quay psi (0 = mo toi da, PSI_CLOSE = 2 mat kep cham nhau) va be rong ho kep."""
    psi = PSI_REF - open_deg
    gap = 2 * (GCD / 2 + CRANK_L * math.cos(math.radians(psi)) - P_IN)
    return psi, gap


def place_gripper(open_deg=0.0):
    """Tra ve dict {ten: shape} cua co cau kep o goc servo J6 = open_deg (tinh tu tu the lap)."""
    psi, _ = gripper_state(open_deg)
    pr = math.radians(psi)
    out = {}
    gd = gear_crank(True).rotate((0, 0, 0), (0, 0, 1), open_deg).translate((XG, GCD / 2, Z_GEAR_BOT))
    gi = gear_crank(False).rotate((0, 0, 0), (0, 0, 1), -open_deg).translate((XG, -GCD / 2, Z_GEAR_BOT))
    out["W3_banh_rang_tay_quay_chu_dong"] = gd
    out["W4_banh_rang_tay_quay_bi_dong"] = gi
    for sy, nm in ((1, "a"), (-1, "b")):
        ang = sy * (90.0 - psi)
        out[f"W5_thanh_noi_{nm}"] = (front_link().rotate((0, 0, 0), (0, 0, 1), ang)
                                     .translate((LINK_FX, sy * GCD / 2, Z_LINK_BOT)))
        q = (XG + CRANK_L * math.sin(pr), sy * (GCD / 2 + CRANK_L * math.cos(pr)), Z_JAW_BOT)
        out[f"W6_ngam_{nm}"] = jaw(sy).translate(q)
    return out


# ================================================================= SERVO GIA (de kiem tra va cham, khong in)
def servo_dummy(axis_z_up=True):
    """Servo MG90S, goc toa do tai tam truc ra tren mat day, than doc theo +X tu truc ve phia sau = -X."""
    body = box(-(SV_L - SV_SH_OFF), SV_SH_OFF, -SV_W / 2, SV_W / 2, 0, SV_H)
    tab_x0 = -(SV_L - SV_SH_OFF) - (SV_TAB_L - SV_L) / 2
    body = body.union(box(tab_x0, tab_x0 + SV_TAB_L, -SV_W / 2, SV_W / 2, SV_TAB_Z, SV_TAB_Z + SV_TAB_T))
    body = body.union(cyl(0, 0, SV_H, SV_BUMP, 5.9))
    body = body.union(cyl(0, 0, SV_BUMP, SV_SPLINE, 2.4))
    return body


def place_j5_dummy():
    return servo_dummy().translate((A_J5, 0, Z0))


def place_j6_dummy():
    # than doc theo +Y: xoay -90 do quanh Z (than tu truc keo dai ve +Y)
    return servo_dummy().rotate((0, 0, 0), (0, 0, 1), -90).translate((J6_SX, J6_SY, Z_J6_BOT))


if __name__ == "__main__":
    A = part_a()
    B = part_b()
    parts = {"W1_partA_J5_mount": A, "W2_partB_gripper_frame": B,
             "W3_banh_rang_tay_quay_chu_dong": gear_crank(True),
             "W4_banh_rang_tay_quay_bi_dong": gear_crank(False),
             "W5_thanh_noi_truoc_x2": front_link(),
             "W6a_ngam_kep_trai": jaw(+1),
             "W6b_ngam_kep_phai": jaw(-1)}
    for name, p in parts.items():
        cq.exporters.export(p, os.path.join(OUT, name + ".stl"), tolerance=0.02, angularTolerance=0.15)
        cq.exporters.export(p, os.path.join(OUT, name + ".step"))
        bb = p.val().BoundingBox()
        print(f"{name}: volume {p.val().Volume()/1000:.2f} cm3, bbox "
              f"{[round(v,1) for v in (bb.xlen, bb.ylen, bb.zlen)]}")
    asm = (cq.Assembly()
           .add(A, name="A", color=cq.Color(0.2, 0.5, 0.9))
           .add(B, name="B", color=cq.Color(0.95, 0.6, 0.1))
           .add(place_j5_dummy(), name="J5", color=cq.Color(0.3, 0.3, 0.3))
           .add(place_j6_dummy(), name="J6", color=cq.Color(0.3, 0.3, 0.3)))
    for n, p in place_gripper(0).items():
        asm.add(p, name=n, color=cq.Color(0.3, 0.8, 0.3))
    asm.save(os.path.join(OUT, "W0_assembly_reference.step"))
    for d in (40, 20, 0, -20, -35):
        psi, gap = gripper_state(d)
        print(f"J6 {d:+4d} deg: psi {psi:5.1f}, ho kep {gap:5.1f} mm")
    print("Z levels:", dict(floor=(Z_FLOOR_BOT, Z_FLOOR_TOP), deck=(Z_DECK_BOT, Z_DECK_TOP),
                            up=(Z_UP_BOT, Z_UP_TOP), gear=(Z_GEAR_BOT, Z_GEAR_TOP),
                            link=(Z_LINK_BOT, Z_LINK_TOP), jaw=(Z_JAW_BOT, Z_JAW_TOP), j6_bot=Z_J6_BOT))
