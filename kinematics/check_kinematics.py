"""Verification report and figures for kinematics.py, using the CAD assembly.

 [1] the joint axes in kinematics.py pass through the servo horns of the CAD model
 [2] round trip on 5000 random poses: forward -> inverse -> forward
 [3] the real CAD meshes posed by inverse kinematics (out/ik_4_tu_the.png)
 [4] workspace plots (out/vung_lam_viec.png)
 [5] fast collision check vs. the full CAD meshes
 GIF of a pick-and-place driven by inverse kinematics (out/gap_tha.gif)

Run: python check_kinematics.py      (unit tests: python -m pytest -q)
"""
import os, sys, math, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "wrist_6dof"))
sys.stdout.reconfigure(encoding="utf-8")
import kinematics as K

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)


# ------------------------------------------------------------------ [2] round trip (no CAD needed)
def roundtrip(n=5000, seed=1):
    rng = np.random.default_rng(seed)
    ok = fail = 0
    worst_p = worst_a = 0.0
    fails = []
    for _ in range(n):
        q = rng.uniform(K.LIMITS[:, 0], K.LIMITS[:, 1])
        j6 = rng.uniform(K.J6_CLOSE_MIN, K.J6_OPEN_MAX)
        p, a, _ = K.fk(q, j6)
        try:
            q2 = K.ik(p, a, j6, q4_prev=q[3], q_ref=q, elbow_up=None, check_collision=False)
        except K.IKError as e:
            fail += 1
            fails.append(str(e)[:40])
            continue
        p2, a2, _ = K.fk(q2, j6)
        worst_p = max(worst_p, np.linalg.norm(p2 - p))
        worst_a = max(worst_a, math.degrees(math.acos(min(1, max(-1, a2 @ a)))))
        ok += 1
    return ok, fail, worst_p, worst_a, fails


if __name__ == "__main__":
    t = time.time()
    ok, fail, wp, wa, fails = roundtrip()
    print(f"[2] Round trip, 5000 poses: solved {ok}, failed {fail}; "
          f"max error: position {wp:.1e} mm, direction {wa:.1e} deg  ({time.time() - t:.1f}s)")
    if fails:
        from collections import Counter
        print("    reasons:", Counter(f.split(":")[0] for f in fails).most_common(3))
    t = time.time()
    for _ in range(2000):
        K.ik((200, 20, 60), (0, 0, -1))
    print(f"    Python speed: {(time.time() - t) / 2000 * 1e3:.3f} ms per inverse-kinematics call")

    # ------------------------------------------------------------------ CAD
    import manual_geometry as G
    import manual_render as MR
    import full_arm_assembly as F
    import wrist_cad as W
    import cad_bridge
    CAD = cad_bridge.load()
    P, B, O, to_base = CAD.parts, CAD.B, CAD.O, CAD.to_base

    # [1] joint axes through the horn centres
    def dist_line(pt, p0, ax):
        v = pt - p0
        return np.linalg.norm(v - (v @ ax) * ax)
    hc = {k: to_base(P[k]["t"].reshape(-1, 3)).mean(0) for k in ("horn_J1", "horn_J2", "horn_J3")}
    print("[1] Distance joint axis -> horn centre (mm): "
          f"J1 {dist_line(hc['horn_J1'], np.zeros(3), K.AX_Z):.2f}, "
          f"J2 {dist_line(hc['horn_J2'], K.P_J2, K.AX_Y):.2f}, "
          f"J3 {dist_line(hc['horn_J3'], K.P_J3, K.AX_Y):.2f}")
    j5c = to_base(F.ORIGIN + W.A_J5 * F.R_W[:, 0])
    j4c = to_base(F.ORIGIN)
    print(f"    wrist centre CAD vs kinematics: {np.linalg.norm(j5c - K.P_W):.3f} mm; "
          f"J4 horn on the J4 axis: {dist_line(j4c, K.P_W, K.AX_J4):.3f} mm")

    groups = CAD.groups
    Bw, Bi = CAD.world_to_base, CAD.base_to_world
    pose_mats = CAD.pose_mats

    def moving_min_z(q):
        M = pose_mats(q)
        zmin = 1e9
        for n, g in groups.items():
            if g <= 0:
                continue
            v = P[n]["t"].reshape(-1, 3)[::4]
            vb = (M[n][:3, :3] @ v.T).T + M[n][:3, 3]
            zmin = min(zmin, (to_base(vb)[:, 2]).min())
        return zmin

    # target markers (red spheres)
    import cadquery as cq

    def add_marker(name, pb, col=(0.9, 0.1, 0.1), r=5):
        T = G.tris(cq.Workplane("XY").sphere(r), 0.3)
        P[name] = dict(t=T + (Bi[:3, :3] @ pb + Bi[:3, 3]), col=col, kind="part", d=None)
        groups[name] = -1

    S = MR.Scene(P, (900, 700))
    view = lambda az, el: (math.cos(math.radians(el)) * (math.cos(math.radians(az)) * G.FWJ
                                                         + math.sin(math.radians(az)) * G.NSJ)
                           + math.sin(math.radians(el)) * G.UPW)

    def render(q, j6, markers, v, fname, title=None, size=(900, 700)):
        M = pose_mats(q)
        items = []
        for n in P:
            if groups[n] == -1:
                if n in markers:
                    items.append((n, np.eye(4), "new"))
                continue
            items.append((n, M[n], "new"))
        pts = np.concatenate([(M[n][:3, :3] @ P[n]["t"].reshape(-1, 3)[::50].T).T + M[n][:3, 3]
                              for n in P if groups[n] >= 0] + [P[m]["t"].reshape(-1, 3) for m in markers])
        im = S.render(items, v, pts, size=size, margin=1.05)
        if title:
            from PIL import ImageDraw, ImageFont
            d = ImageDraw.Draw(im)
            d.rectangle((0, 0, size[0], 44), fill=(29, 78, 137))
            d.text((14, 22), title, font=ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 22),
                   fill="white", anchor="lm")
        if fname:
            im.save(os.path.join(OUT, fname))
        return im

    # [3] inverse-kinematics poses on the CAD model
    cases = [("A: gắp từ trên xuống, trước mặt 200 mm", (200, 0, 30), (0, 0, -1)),
             ("B: duỗi ngang ra trước, cao 150 mm", (260, 30, 150), (1, 0, 0)),
             ("C: bên trái, nghiêng 45° xuống", (40, 190, 60), (0, 0.7, -0.7)),
             ("D: bên phải sát bàn, gắp từ trên", (120, -170, 25), (0, 0, -1))]
    from PIL import Image
    tiles = []
    print("[3] Inverse-kinematics poses on the CAD model:")
    for i, (name, tgt, a) in enumerate(cases):
        q = K.ik(tgt, a)
        p, aa, _ = K.fk(q)
        mz = moving_min_z(q)
        add_marker(f"tgt{i}", np.array(tgt, float))
        print(f"    {name}: q = {np.round(q, 1).tolist()}  servo = {np.round(K.joint_to_servo_deg(q), 0).tolist()}"
              f"  error {np.linalg.norm(p - tgt):.1e} mm, lowest point of the arm = {mz:.1f} mm "
              f"{'OK' if mz > 0 else 'TOUCHES THE TABLE'}")
        tiles.append(render(q, 10, [f"tgt{i}"], view(-55, 22), None,
                            f"{name}  |  J = {np.round(q, 0).astype(int).tolist()}", size=(860, 640)))
    sheet = Image.new("RGB", (1720, 1280), "white")
    for i, im in enumerate(tiles):
        sheet.paste(im, ((i % 2) * 860, (i // 2) * 640))
    sheet.save(os.path.join(OUT, "ik_4_tu_the.png"))

    # [5] fast collision check (hull points) vs. the full CAD meshes
    rng = np.random.default_rng(11)
    n = miss = extra = 0
    for _ in range(700):
        tgt = np.array([rng.uniform(30, 260), rng.uniform(-220, 220), rng.uniform(0, 80)])
        a = [(0, 0, -1), (1, 0, -1), (0, 1, -1), (1, 0, 0)][rng.integers(4)]
        try:
            q = K.ik(tgt, a, check_collision=False)
        except K.IKError:
            continue
        n += 1
        M = pose_mats(q)
        zmin, bad = 1e9, False
        for nm, g in groups.items():
            if g < 3:
                continue
            v = P[nm]["t"].reshape(-1, 3)[::3]
            vb = to_base((M[nm][:3, :3] @ v.T).T + M[nm][:3, 3])
            zmin = min(zmin, vb[:, 2].min())
            r = np.hypot(vb[:, 0], vb[:, 1])
            bad |= bool(np.any((r < 61) & (vb[:, 2] < 56)) or np.any((r < 49) & (vb[:, 2] < 122)))
        cad_ok = zmin > 0 and not bad
        fast_ok = K.collision(q) is None
        miss += fast_ok and not cad_ok
        extra += cad_ok and not fast_ok
    print(f"[5] Fast collision check vs CAD meshes, {n} poses near the table: missed {miss}, "
          f"over-cautious (safe but rejected because of the clearance) {extra}")

    # [4] workspace
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 6.5))
    rng = np.random.default_rng(3)
    pts = []
    for _ in range(25000):
        q = rng.uniform(K.LIMITS[:, 0], K.LIMITS[:, 1]); q[0] = 0
        p, a, _ = K.fk(q)
        if K.collision(q) is None:
            pts.append(p)
    pts = np.array(pts)
    ax[0].scatter(pts[:, 0], pts[:, 2], s=1, c="#9ec5ee", label="TCP đi tới được, không va chạm (J1 = 0, mọi hướng kẹp)")
    xs = np.arange(-60, 340, 5); zs = np.arange(0, 330, 5)
    top = np.zeros((len(zs), len(xs)), bool)
    for i, z in enumerate(zs):
        for j, x in enumerate(xs):
            try:
                K.ik((x, 0, z), (0, 0, -1)); top[i, j] = True
            except K.IKError:
                pass
    X, Z = np.meshgrid(xs, zs)
    ax[0].scatter(X[top], Z[top], s=6, c="#1d4e89", label="gắp thẳng từ trên xuống được")
    ax[0].axhline(0, color="k", lw=1)
    ax[0].add_patch(plt.Rectangle((-61, 0), 122, 56, color="0.4", alpha=.5))
    ax[0].add_patch(plt.Rectangle((-49, 56), 98, 66, color="0.6", alpha=.5))
    ax[0].plot([0, K.P_J2[0], K.P_J3[0], K.P_W[0], K.fk([0] * 5)[0][0]],
               [0, K.P_J2[2], K.P_J3[2], K.P_W[2], K.fk([0] * 5)[0][2]], "o-", color="#e07b00", lw=3,
               label="tư thế lắp (mọi khớp 0°)")
    ax[0].set_aspect("equal"); ax[0].set_xlabel("x - phía trước (mm)"); ax[0].set_ylabel("z - chiều cao (mm)")
    ax[0].set_title("Nhìn ngang: vùng với tới"); ax[0].legend(loc="upper right", fontsize=8); ax[0].grid(alpha=.3)
    # top view: top-down grasps at z = 20 mm
    gx = np.arange(-330, 335, 6)
    g = np.zeros((len(gx), len(gx)), bool)
    for i, y in enumerate(gx):
        for j, x in enumerate(gx):
            try:
                K.ik((x, y, 20), (0, 0, -1)); g[i, j] = True
            except K.IKError:
                pass
    Xg, Yg = np.meshgrid(gx, gx)
    ax[1].scatter(Xg[g], Yg[g], s=5, c="#1d4e89", label="gắp được vật cao 20 mm từ trên xuống")
    ax[1].add_patch(plt.Circle((0, 0), 60.5, color="0.4", alpha=.5, label="đế Base"))
    r = np.hypot(Xg[g], Yg[g])
    ax[1].set_title(f"Nhìn từ trên, độ cao 20 mm: bán kính gắp từ {r.min():.0f} tới {r.max():.0f} mm")
    ax[1].set_aspect("equal"); ax[1].set_xlabel("x - phía trước (mm)"); ax[1].set_ylabel("y - bên trái (mm)")
    ax[1].legend(loc="upper right", fontsize=8); ax[1].grid(alpha=.3)
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, "vung_lam_viec.png"), dpi=90)
    print(f"[4] Top-down grasps at z = 20 mm: radius {r.min():.0f} - {r.max():.0f} mm (J1 +-90 deg)")

    # pick-and-place GIF: move a 24 x 40 mm cylinder from A to B, jaws driven by J6
    RW, OW = F.R_W, F.ORIGIN
    TW = np.eye(4); TW[:3, :3] = RW; TW[:3, 3] = OW
    TWi = np.linalg.inv(TW)

    def grip_tf(name, j6):
        """CAD-world transform (zero pose) moving a gripper part from J6 = 10 deg to J6 = j6."""
        d = j6 - 10.0
        po, pn = math.radians(W.PSI_REF - 10.0), math.radians(W.PSI_REF - j6)
        L = np.eye(4)

        def rz(cx, cy, ang):
            T = np.eye(4); c, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
            T[:2, :2] = [[c, -s_], [s_, c]]
            T[:2, 3] = np.array([cx, cy]) - T[:2, :2] @ np.array([cx, cy])
            return T
        if name == "W3" or name.startswith(("horn_J6", "s_hJ6_", "cscrew_J6")):
            L = rz(W.XG, W.GCD / 2, d)
        elif name == "W4":
            L = rz(W.XG, -W.GCD / 2, -d)
        elif name in ("W5a", "W5b"):
            sy = 1 if name == "W5a" else -1
            L = rz(W.LINK_FX, sy * W.GCD / 2, sy * d)
        elif name in ("W6a", "W6b") or name.startswith(("pin_rear", "pin_front")):
            sy = 1 if name in ("W6a", "pin_rear0", "pin_front0") else -1
            L[0, 3] = W.CRANK_L * (math.sin(pn) - math.sin(po))
            L[1, 3] = sy * W.CRANK_L * (math.cos(pn) - math.cos(po))
        else:
            return None
        return TW @ L @ TWi

    a = (0, 0, -1)
    OBJ_D, OBJ_H = 24.0, 40.0
    A_, Bp = np.array([130, -70, 25.0]), np.array([70, 120, 25.0])
    # table surface around the mounting board
    tbl = G.tris(cq.Workplane("XY").box(520, 560, 11.5, centered=(False, False, False))
                 .translate((-200, -280, -11.7)), 0.5)
    P["table"] = dict(t=tbl @ np.linalg.inv(B).T + O, col=(0.86, 0.86, 0.84), kind="part", d=None)
    groups["table"] = -1
    up = np.array([0, 0, 70.0])
    J_OPEN, J_GRIP = 30.0, K.gripper_j6_for_gap(OBJ_D - 1.0)
    obj = G.tris(cq.Workplane("XY").circle(OBJ_D / 2).extrude(OBJ_H), 0.3)
    P["obj"] = dict(t=obj @ np.linalg.inv(B).T + O, col=(0.85, 0.2, 0.2), kind="part", d=None)
    groups["obj"] = -1
    seq = []                                   # (q, j6, vi tri tam day vat)

    def move(p0, p1, j6, carry):
        for q in K.plan_line(p0, p1, a, j6, speed_mm_s=110, dt=0.05, q_start=seq[-1][0] if seq else None)[::2]:
            tcp = K.fk(q, j6)[0]
            seq.append((q, j6, (tcp - np.array([0, 0, 25.0])) if carry else carry_pos[0]))

    def grip(p, j0, j1, carry_after):
        for j6 in np.linspace(j0, j1, 6):
            seq.append((K.ik(p, a, j6, q_ref=seq[-1][0] if seq else None), j6, p - np.array([0, 0, 25.0])))
        if not carry_after:
            carry_pos[0] = p - np.array([0, 0, 25.0])

    carry_pos = [A_ - np.array([0, 0, 25.0])]
    move(A_ + up, A_, J_OPEN, False)
    grip(A_, J_OPEN, J_GRIP, True)
    move(A_, A_ + up, J_GRIP, True)
    move(A_ + up, Bp + up, J_GRIP, True)
    move(Bp + up, Bp, J_GRIP, True)
    grip(Bp, J_GRIP, J_OPEN, False)
    move(Bp, Bp + up, J_OPEN, False)
    for q, j6, _ in seq:
        assert K.collision(q) is None

    def frame_items(q, j6, objpos):
        M = pose_mats(q)
        items = []
        for n, g in groups.items():
            if g < 0:
                continue
            T = M[n]
            gt = grip_tf(n, j6) if g == 5 else None
            if gt is not None:
                T = T @ gt
            items.append((n, T, "new"))
        To = np.eye(4); To[:3, 3] = np.linalg.inv(B) @ objpos
        items.append(("obj", To, "new"))
        items.append(("table", np.eye(4), "new"))
        return items, M

    allpts = []
    for q, j6, op in seq[::4]:
        M = pose_mats(q)
        allpts += [(M[n][:3, :3] @ P[n]["t"].reshape(-1, 3)[::200].T).T + M[n][:3, 3] for n in P if groups[n] >= 0]
    for c in (A_, Bp):                         # keep both cup positions inside the frame
        allpts.append(np.linalg.inv(B) @ (c - np.array([0, 0, 25.0]))
                      + P["obj"]["t"].reshape(-1, 3)[::20])
    allpts = np.concatenate(allpts)
    from PIL import ImageDraw, ImageFont
    fnt = ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf", 20)
    fnt2 = ImageFont.truetype("C:/Windows/Fonts/consola.ttf", 17)
    frames = []
    for k, (q, j6, op) in enumerate(seq):
        items, _ = frame_items(q, j6, op)
        im = S.render(items, view(-60, 25), allpts, size=(760, 600), margin=1.18).convert("RGB")
        d = ImageDraw.Draw(im)
        d.rectangle((0, 0, 760, 40), fill=(29, 78, 137))
        d.text((12, 20), "Gắp – thả bằng động học ngược (kinematics.py)", font=fnt, fill="white", anchor="lm")
        sv = K.joint_to_servo_deg(q, j6)
        d.rectangle((0, 562, 760, 600), fill="white")
        d.text((12, 580), "servo: " + "  ".join(f"J{i + 1}={v:5.1f}" for i, v in enumerate(sv)), font=fnt2,
               fill=(40, 40, 40), anchor="lm")
        frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=200))
    frames[0].save(os.path.join(OUT, "gap_tha.gif"), save_all=True, append_images=frames[1:], duration=90,
                   loop=0, optimize=True)
    print(f"    pick-and-place GIF: {len(frames)} frames -> out/gap_tha.gif (grip J6 = {J_GRIP:.1f} deg)")
