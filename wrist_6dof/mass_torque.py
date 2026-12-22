"""Khoi luong, trong tam cum co tay va mo-men cac khop (truong hop xau nhat: tay duoi ngang).
Chay: python mass_torque.py"""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wrist_cad as W
import cadquery as cq

RHO_PLA = 1.24e-3        # g/mm3
FILL    = 0.85           # chi tiet mong 3 mm in 4 vach -> gan dac
M_MG90S, M_MG996R = 13.4, 55.0
PAYLOAD = 50.0           # g, vat kep
SCREWS  = 4.0            # g, vit M3 + M2 + 2 horn

def mc(shape):
    s = shape.val()
    v = s.Volume()
    c = cq.Shape.centerOfMass(s)
    return v * RHO_PLA * FILL, (c.x, c.y, c.z)

G = W.place_gripper(-30)          # gan dong: ngam o xa nhat ve phia truoc (truong hop xau nhat)
items = {
    "Part A":         mc(W.part_a()),
    "Part B":         mc(W.part_b()),
    **{k[:2] + " " + k[3:][:18]: mc(v) for k, v in G.items()},
    "Servo J5":       (M_MG90S, cq.Shape.centerOfMass(W.place_j5_dummy().val()).toTuple()),
    "Servo J6":       (M_MG90S, cq.Shape.centerOfMass(W.place_j6_dummy().val()).toTuple()),
    "Vit + horn":     (SCREWS, (W.XG - 5, 0, 0)),
}
print("Chi tiet              khoi luong (g)   trong tam x,y,z (mm, tu mat horn J4)")
tot = 0; sx = sy = sz = 0
for k, (m, c) in items.items():
    print(f"  {k:18s} {m:6.1f}         ({c[0]:5.1f}, {c[1]:5.1f}, {c[2]:5.1f})")
    tot += m; sx += m * c[0]; sy += m * c[1]; sz += m * c[2]
cg = (sx / tot, sy / tot, sz / tot)
print(f"  {'TONG cum co tay':18s} {tot:6.1f}         ({cg[0]:5.1f}, {cg[1]:5.1f}, {cg[2]:5.1f})")

# phan quay theo J5 (moi thu tru part A va servo J5)
mov = {k: v for k, v in items.items() if k not in ("Part A", "Servo J5")}
mm = sum(m for m, _ in mov.values())
mx = sum(m * c[0] for m, c in mov.values()) / mm
_psi, _ = W.gripper_state(-30)
GRIP_X = W.XG + W.CRANK_L * math.sin(math.radians(_psi)) + (W.PAD_X0 + W.PAD_X1) / 2   # tam mat kep
print(f"\nPhan quay theo J5: {mm:.1f} g, trong tam cach truc J5 {mx - W.A_J5:.1f} mm; vat kep cach truc J5 {GRIP_X - W.A_J5:.1f} mm")

# ------------------------------------------------ mo-men (kg.cm) - hinh hoc tay goc cua tac gia
L1 = 127.0   # vai -> khuyu (do tu Arm 01)
L2 = 95.0    # khuyu -> mat horn J4 (do tu Arm 02)
M_ARM01, CG_ARM01 = 40.0, L1 / 2          # Arm 01 in ~63 cm3 dac -> ~40 g
M_ARM02, CG_ARM02 = 34.0, 43.0            # Arm 02 ~50 cm3 dac -> ~34 g
M_J4, CG_J4 = M_MG90S, L2 - 20            # servo J4 nam trong dau Arm 02
M_ELB = M_MG996R                          # servo khuyu nam o khop khuyu

def gcm(m, d): return m * d / 10000.0    # g*mm -> kg*cm

for label, wrist_m, wrist_cg, grip in (
        ("Arm 03 goc cua tac gia (khong kep)", 15.0, 20.0, 35.0),
        ("Cum co tay moi (J5 + J6 + kep)", tot, cg[0], GRIP_X)):
    for pl in (0.0, PAYLOAD):
        t5 = gcm(mm, mx - W.A_J5) + gcm(pl, GRIP_X - W.A_J5) if "moi" in label else 0
        t3 = gcm(M_ARM02, CG_ARM02) + gcm(M_J4, CG_J4) + gcm(wrist_m, L2 + wrist_cg) + gcm(pl, L2 + grip)
        t2 = (gcm(M_ARM01, CG_ARM01) + gcm(M_ELB, L1) + gcm(M_ARM02, L1 + CG_ARM02) + gcm(M_J4, L1 + CG_J4)
              + gcm(wrist_m, L1 + L2 + wrist_cg) + gcm(pl, L1 + L2 + grip))
        print(f"\n{label}, vat {pl:.0f} g:")
        if t5:
            print(f"  J5 (MG90S, stall 1.8-2.2): {t5:5.2f} kg.cm  -> {t5/1.8*100:4.0f}% stall @4.8V")
        print(f"  Khuyu (MG996R, 9.4-11):     {t3:5.2f} kg.cm  -> {t3/9.4*100:4.0f}% stall @4.8V, {t3/11*100:4.0f}% @6V")
        print(f"  Vai   (MG996R, 9.4-11):     {t2:5.2f} kg.cm  -> {t2/9.4*100:4.0f}% stall @4.8V, {t2/11*100:4.0f}% @6V")
