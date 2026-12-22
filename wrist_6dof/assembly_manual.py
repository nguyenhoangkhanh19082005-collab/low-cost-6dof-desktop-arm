"""Sach huong dan lap rap kieu LEGO (PDF) + GIF dong cho tung buoc.
Chay: python assembly_manual.py  ->  ../HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf va out/huong_dan_lap/gif/*.gif"""
import os, sys, math, time
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import manual_geometry as G
import manual_render as MR
import full_arm_assembly as F

HERE = os.path.dirname(os.path.abspath(__file__))
sys.stdout.reconfigure(encoding="utf-8")
ROOT = os.path.dirname(HERE)
OUTD = os.path.join(HERE, "out", "huong_dan_lap")
GIFD = os.path.join(OUTD, "gif")
PDF = os.path.join(ROOT, "HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf")
os.makedirs(GIFD, exist_ok=True)

UP, NS, FW = G.UPW, G.NSJ, G.FWJ
RW = F.R_W
XW, YW, ZW = RW[:, 0], RW[:, 1], RW[:, 2]


def V(az, el):
    a, e = math.radians(az), math.radians(el)
    return math.cos(e) * (math.cos(a) * FW + math.sin(a) * NS) + math.sin(e) * UP


def VW(x, y, z):
    return RW @ np.array([x, y, z], float)


# ------------------------------------------------------------------ ten hien thi cho tung loai chi tiet
def ptype(n):
    T = [("s_J1_", "M25x8"), ("s_pivot", "M25x8"), ("s_J2_", "M25x10"), ("s_J3_", "M25x10"),
         ("s_idler", "M25x16"), ("w_pivot", "wM25"), ("w_idler", "wM25"), ("wt2_", "wM2"), ("wh_J5_", "wM2"), ("wt_", "wM3"),
         ("w_J", "wM2"), ("s_hJ1_", "M2x8"), ("s_J5_", "M16x8"), ("s_J6_", "M2x8"), ("s_hJ2_", "M2x10"),
         ("s_hJ3_", "M2x10"), ("s_J4_", "M2x10"), ("s_hJ4_", "M2x6"), ("s_hJ5_", "M2x6"), ("s_hJ6_", "M2x6"),
         ("cscrew_J1", "cM3"), ("cscrew_J2", "cM3"), ("cscrew_J3", "cM3"),
         ("cscrew_J", "cM2"), ("wood", "wood"), ("pin_post", "pin10"), ("pin_rear", "pin12"),
         ("pin_front", "pin17"), ("horn_J4", "horn2"), ("horn_J5", "horn1"), ("horn_J6", "horn1"),
         ("horn_J", "hornR"), ("servo_J1", "mg996r"), ("servo_J2", "mg996r"), ("servo_J3", "mg996r"),
         ("servo_J", "mg90s"), ("cover_J2", "C1"), ("cover_J3", "C2"), ("W5", "W5")]
    for pre, k in T:
        if n.startswith(pre):
            return k
    return n


LABEL = {"M25x8": "Vít M2.5 × 8", "M25x10": "Vít M2.5 × 10", "M25x16": "Vít M2.5 × 16",
         "M16x8": "Vít M1.6 × 8", "M2x4": "Vít M2 × 4 (đã có)", "M2x6": "Vít M2 × 6 (đã có)",
         "M2x8": "Vít M2 × 8 (đã có)", "M2x10": "Vít M2 × 10 (đã có)",
         "wM3": "Long đen M3", "wM25": "Long đen M2.5", "wM2": "Long đen M2",
         "bag": "Vít tai (túi MG90S)", "cM3": "Vít tâm horn (túi MG996R)",
         "cM2": "Vít tâm horn (túi MG90S)", "wood": "Vít gỗ đầu bằng 3 × 12", "pin10": "Chốt kẹp giấy dài 10",
         "pin12": "Chốt kẹp giấy dài 12", "pin17": "Chốt kẹp giấy dài 17", "horn2": "Horn 2 cánh (cắt ≤ 22 mm)",
         "horn1": "Horn 1 cánh MG90S", "hornR": "Horn tròn MG996R", "mg996r": "Servo MG996R",
         "mg90s": "Servo MG90S", "C1": "Vỏ C1 (file 12)", "C2": "Vỏ C2 (file 13)", "Base": "Base (file 01)",
         "Waist": "Waist (file 02)", "Arm01": "Arm 01 (file 03)", "Arm02": "Arm 02 (file 04)",
         "W1_partA": "Part A (file 05)", "W2_partB": "Part B (file 06)", "W3": "Bánh răng chủ động (file 07)",
         "W4": "Bánh răng bị động (file 08)", "W5": "Thanh nối (file 09a, 09b)", "W6a": "Ngàm trái (file 10)",
         "W6b": "Ngàm phải (file 11)", "Board": "Tấm gỗ ~20 × 20 cm"}


def screws_of(P, prefix):
    return [k for k in P if k.startswith(prefix)]


# ------------------------------------------------------------------ cac buoc lap
def steps(P):
    def scr(prefix, dist):
        return [(k, -P[k]["d"] * dist) for k in screws_of(P, prefix)]

    S = []
    S.append(dict(t="Bắt đế xuống tấm gỗ", new=[("Board", 0 * UP)] + [("Base", UP * 70)] + scr("wood", 35),
                  view=V(-50, 35),
                  notes=["Đặt Base lên giữa tấm gỗ, lỗ luồn dây ở thành đế quay về phía sau (phía đặt mạch điện).",
                         "Dùi lỗ trước bằng đinh rồi bắt 4 vít gỗ đầu bằng. Bước này có thể bỏ qua nếu chưa có tấm gỗ,",
                         "nhưng khi tay vươn ra xa, đế không bắt chặt sẽ dễ bị lật."]))
    S.append(dict(t="Lắp servo J1 (đế xoay) vào Base", new=[("servo_J1", UP * 90)] + scr("wt_J1_", 22) + scr("s_J1_", 34),
                  view=V(-50, 40), ghost=["Base"],
                  notes=["Thả servo MG996R từ trên xuống, trục ra hướng LÊN, tai servo nằm trên 4 cột có lỗ.",
                         "Luồn dây servo ra lỗ Ø10 ở thành đế trước khi bắt vít.",
                         "4 vít M2.5 × 8 + long đen M3: VẶN bằng tua vít cho vít tự tạo ren trong lỗ mồi. Kẹt ngay đầu lỗ thì hơ nóng vít."]))
    S.append(dict(t="Gắn horn tròn lên servo J1", new=[("horn_J1", UP * 35), ("cscrew_J1", UP * 60)],
                  view=V(-50, 35), focus=["servo_J1", "horn_J1"], ghost=["Base"],
                  notes=["QUAN TRỌNG: trước khi gắn horn, chạy sketch set_90 để đưa servo về đúng 90°.",
                         "Ấn horn tròn vào trục rồi bắt vít tâm (vít có sẵn trong túi phụ kiện servo).",
                         "Đáy Waist không có lỗ chừa tua vít ở tâm, nên phải bắt vít tâm TRƯỚC khi úp Waist lên."]))
    S.append(dict(t="Úp Waist lên horn J1", new=[("Waist", UP * 70)] + scr("w_J1_", 22) + scr("s_hJ1_", 40),
                  view=V(-50, 35),
                  notes=["Xoay Waist sao cho giá đỡ vai hướng về phía trước khi servo đang ở 90°.",
                         "Bắt 2 vít M2 × 8 (lót long đen M2) từ mặt trên Waist: vít lọt qua lỗ Waist rồi ăn ren vào lỗ horn.",
                         "Vít lọt qua lỗ Waist là ĐÚNG (đây là lỗ xuyên), lực giữ nằm ở lỗ horn bên dưới."]))
    S.append(dict(t="Lắp servo J2 (vai) và vỏ bọc C1",
                  new=[("servo_J2", -NS * 75), ("cover_J2", -NS * 120)] + scr("wt_J2_", 140) + scr("s_J2_", 160),
                  view=V(-115, 22),
                  notes=["Đưa servo vào giá đỡ vai từ phía sau, trục ra xuyên qua lỗ tròn sang phía trước.",
                         "Úp vỏ C1 lên thân servo: bích mỏng của vỏ nằm đè lên 2 tai servo, lỗ bích trùng lỗ tai.",
                         "Bắt 4 vít M2.5 × 10 + long đen M3 qua bích, qua tai vào Waist. Dây servo ra ở khe sát đáy vỏ."]))
    S.append(dict(t="Gắn horn tròn lên servo J2", new=[("horn_J2", NS * 30), ("cscrew_J2", NS * 55)],
                  view=V(75, 15), focus=["horn_J2", "servo_J2"],
                  notes=["Servo J2 phải đang ở 90° (chạy sketch set_90).",
                         "Ấn horn tròn vào trục, bắt vít tâm. Hai lỗ trên horn dùng để bắt Arm 01 nên xoay horn",
                         "sao cho 2 lỗ đối xứng nằm theo phương thẳng đứng."]))
    S.append(dict(t="Lắp Arm 01 lên vai", new=[("Arm01", NS * 70)] + scr("w_J2_", 25) + scr("s_hJ2_", 45),
                  view=V(65, 20), focus=["horn_J2", "servo_J2", "Waist"],
                  notes=["Áp đầu dưới Arm 01 vào horn J2, Arm 01 dựng thẳng đứng (servo đang ở 90°).",
                         "Bắt 2 vít M2 × 10 (lót long đen M2) từ mặt ngoài Arm 01 vào lỗ horn.",
                         "Lỗ Ø7.5 ở giữa để nhìn thấy vít tâm horn, không cần bắt gì vào đó."]))
    # ---- cum Arm 02 (lap rieng)
    S.append(dict(t="Cụm Arm 02: lắp servo J4 (xoay cổ tay)", group="arm02",
                  new=[("Arm02", 0 * UP), ("servo_J4", UP * 50)] + scr("s_J4_", 30),
                  view=V(-60, 35), ghost=["Arm02"], focus=["servo_J4", "s_J4_0", "s_J4_1"],
                  notes=["Làm bước này TRƯỚC khi lắp servo J3, vì sau đó khoang trong Arm 02 bị che.",
                         "Thả servo MG90S vào khoang đầu Arm 02 qua cửa sổ phía trên, đẩy về trước cho trục ló ra",
                         "lỗ đầu Arm 02. Bắt 2 vít M2 × 10 từ trong khoang (tua vít dài). Kẹt thì hơ nóng; lọt thì đổi M2.5 × 10."]))
    S.append(dict(t="Cụm Arm 02: lắp servo J3 (khuỷu) và vỏ bọc C2", group="arm02",
                  new=[("servo_J3", -NS * 75), ("cover_J3", -NS * 120)] + scr("wt_J3_", 140) + scr("s_J3_", 160),
                  view=V(-115, 25),
                  notes=["Giống bước vai: servo vào từ phía sau, trục xuyên sang phía trước.",
                         "Úp vỏ C2. Bích của C2 chỉ có ở tai phía khuỷu (2 lỗ). Tai còn lại bắt thẳng vào Arm 02.",
                         "Cả 4 vít đều là M2.5 × 10 + long đen M3. Lỗ thuôn nên vít chặt dần về cuối, như vậy là bình thường."]))
    S.append(dict(t="Cụm Arm 02: gắn horn tròn lên servo J3", group="arm02",
                  new=[("horn_J3", NS * 30), ("cscrew_J3", NS * 55)],
                  view=V(75, 15), focus=["horn_J3", "servo_J3"],
                  notes=["Servo J3 ở 90°. Ấn horn tròn, bắt vít tâm. 2 lỗ đối xứng của horn nằm theo phương",
                         "vuông góc với Arm 02."]))
    S.append(dict(t="Lắp cụm Arm 02 vào đầu Arm 01 (khuỷu)", mount="arm02", gdir=-NS * 60,
                  new=scr("w_J3_", 25) + scr("s_hJ3_", 45),
                  view=V(40, 25), focus=["horn_J3", "servo_J3", "Arm02", "s_hJ3_0"],
                  notes=["Áp horn J3 vào mặt trong đầu trên Arm 01, Arm 02 nằm ngang chĩa về phía trước.",
                         "Bắt 2 vít M2 × 10 (lót long đen M2) từ mặt ngoài Arm 01 vào lỗ horn J3."]))
    # ---- co tay
    S.append(dict(t="Gắn horn 2 cánh lên servo J4", new=[("horn_J4", XW * 25), ("cscrew_J4", XW * 45)],
                  view=1.0 * XW + 0.55 * UP - 0.6 * NS, focus=["horn_J4", "servo_J4"],
                  notes=["Cắt ngắn horn 2 cánh của MG90S còn tổng dài ≤ 22 mm (cắt đều 2 đầu).",
                         "Servo J4 ở 90°, ấn horn vào trục sao cho 2 cánh nằm ngang, bắt vít tâm."]))
    S.append(dict(t="Lắp Part A lên horn J4", new=[("W1_partA", XW * 50)] + scr("s_hJ4_", 30),
                  view=1.0 * XW + 0.55 * UP - 0.6 * NS, focus=["W1_partA", "horn_J4"],
                  notes=["Úp đĩa Part A lên horn (horn nằm gọn trong rãnh ở mặt sau đĩa).",
                         "Bắt 2 vít M2 × 6 qua 2 rãnh ở mặt trước vào lỗ horn (vít lọt qua rãnh, ăn ren vào horn).",
                         "Mũi vít ló dưới horn ~1,4 mm, khe tới mặt Arm 02 chỉ ~0,4 mm: xoay thử J4 bằng tay, nếu cạ thì tháo",
                         "vít, cắt bớt ~1 mm mũi (hoặc dùng M2 × 5) rồi bắt lại."]))
    S.append(dict(t="Lắp servo J5 vào Part A", new=[("servo_J5", ZW * 45)] + scr("wt2_J5_", 16) + scr("s_J5_", 28),
                  view=VW(0.5, -0.7, 1.0), focus=["W1_partA", "servo_J5"],
                  notes=["Đặt servo, trục ra hướng lên và nằm phía trước. Tai sau nằm trong khe ở tấm lưng.",
                         "Luồn dây servo dưới đệm tai sau rồi ra bên hông. Bắt 2 vít M1.6 × 8 + long đen M2.",
                         "Nếu dùng M2 thay M1.6: BẮT BUỘC hơ nóng vít 3–5 giây rồi mới vặn, nếu không dễ nứt nhựa."]))
    S.append(dict(t="Cụm Part B: gắn horn J5", group="B",
                  new=[("W2_partB", 0 * UP), ("horn_J5", -ZW * 20)] + scr("wh_J5_", 22) + scr("s_hJ5_", 35),
                  view=VW(-0.8, -0.9, 0.75), focus=["W2_partB"],
                  notes=["Đặt horn 1 cánh (để NGUYÊN, không cắt) vào hốc ở MẶT DƯỚI tay trên, cánh hướng về phía kẹp.",
                         "Đầu cánh horn ló ra ngoài qua cửa sổ ở thanh ngang, như vậy là đúng.",
                         "Bắt 2 vít M2 × 6 + long đen M2 từ MẶT TRÊN, qua rãnh dài, vào 2 lỗ bất kỳ trên cánh horn",
                         "nằm dưới rãnh (cách tâm 6–13 mm). Vít ăn ren vào lỗ horn."]))
    S.append(dict(t="Lắp Part B vào trục J5", mount="B", gdir=XW * 55,
                  new=[("cscrew_J5", ZW * 30)] + scr("w_pivot", 18) + scr("s_pivot", 32),
                  view=VW(0.35, -1.0, 0.4), focus=["W1_partA", "servo_J5", "W2_partB"],
                  notes=["Servo J5 ở 90°. Luồn tay dưới của B vào dưới boss Part A, tay trên chụp lên trục J5,",
                         "B chĩa thẳng ra trước. Bắt vít tâm horn qua lỗ Ø5.2 trên tay trên.",
                         "Chốt xoay dưới: M2.5 × 8 + long đen M2.5, vặn sát rồi NỚI 1/4 vòng. KHÔNG dùng vít dài hơn.",
                         "Nếu tay dưới của B còn hở dưới boss Part A: chèn long đen M2.5 vào giữa cho hết hở, KHÔNG ép cong khung.",
                         "Chèn tổng ≥ 2 mm long đen thì đổi sang M2.5 × 10 (vít dài thêm đúng bằng độ dày đã chèn, không hơn)."]))
    S.append(dict(t="Lắp servo J6 (kẹp) vào Part B", new=[("servo_J6", ZW * 50)] + scr("wt2_J6_", 16) + scr("s_J6_", 28),
                  view=VW(0.5, -0.8, 1.0), focus=["W2_partB", "servo_J6"],
                  notes=["Thả servo từ trên xuống lỗ ở sàn Part B, tai đặt lên mặt sàn, trục ra nằm phía trong.",
                         "Bắt 2 vít M2 × 8 + long đen M2, vặn bằng tua vít cho vít tự tạo ren. Mũi vít ló dưới sàn ~2 mm, không sao.",
                         "Part B in bản cũ (lỗ nhỏ): dùng M1.6 × 8, hoặc hơ nóng vít M2."]))
    S.append(dict(t="Lắp 2 thanh nối", new=[("W5a", ZW * 18), ("W5b", ZW * 18)] + scr("pin_post", 35),
                  view=VW(0.6, -0.6, 1.0), focus=["W2_partB", "W5a", "W5b"],
                  notes=["Đặt 2 thanh nối lên 2 cột phía trước sàn Part B.",
                         "Cắm chốt kẹp giấy dài 10 mm qua thanh nối vào lỗ trên đỉnh cột, nhỏ 1 giọt keo 502 ở ĐỈNH CỘT.",
                         "Không để keo dính vào thanh nối: thanh phải quay tự do quanh chốt."]))
    S.append(dict(t="Lắp bánh răng bị động", new=[("W4", ZW * 18)] + scr("w_idler", 30) + scr("s_idler", 45),
                  view=VW(0.6, -0.6, 1.0), focus=["W2_partB", "W4"],
                  notes=["Đặt bánh răng bị động (file 08) lên cột bánh răng.",
                         "Bắt M2.5 × 16 + long đen M2.5 xuyên qua bánh răng vào cột. Vặn tới khi hết rơ nhưng vẫn quay nhẹ."]))
    S.append(dict(t="Cụm bánh răng chủ động: gắn horn J6", group="W3",
                  new=[("W3", 0 * UP), ("horn_J6", -ZW * 18)] + scr("s_hJ6_", 30),
                  view=VW(0.6, -0.9, 0.75), focus=["W3", "horn_J6"],
                  notes=["Đặt horn 1 cánh vào hốc ở mặt dưới bánh răng chủ động (file 07), cánh dọc theo tay quay.",
                         "Bắt 2 vít M2 × 6 từ MẶT TRÊN, qua rãnh dài trên tay quay (cách tâm 6–13 mm), vào 2 lỗ horn nằm dưới rãnh.",
                         "KHÔNG lót long đen, KHÔNG bắt từ dưới lên: đầu vít ở mặt dưới sẽ cấn thanh nối khi kẹp gần đóng."]))
    S.append(dict(t="Lắp bánh răng chủ động lên servo J6", mount="W3", gdir=ZW * 35,
                  new=[("cscrew_J6", ZW * 55)],
                  view=VW(0.6, -0.6, 1.0), focus=["W2_partB", "W3", "W4"],
                  notes=["Servo J6 ở 90°. Ấn bánh răng lên trục J6 sao cho 2 tay quay ĐỐI XỨNG nhau và ăn khớp",
                         "với bánh răng bị động. Mỗi tay quay lệch về trước ~40° so với phương ngang.",
                         "Bắt vít tâm horn qua lỗ giữa bánh răng."]))
    S.append(dict(t="Lắp 2 ngàm kẹp", new=[("W6a", ZW * 25), ("W6b", ZW * 25)] + scr("pin_rear", 45)
                  + scr("pin_front", 45),
                  view=VW(0.6, -0.6, 1.0), focus=["W2_partB", "W6a", "W6b", "W3"],
                  notes=["Đặt mỗi ngàm lên tay quay và thanh nối CÙNG BÊN, mặt kẹp hướng vào trong.",
                         "Chốt kẹp giấy 12 mm: lỗ sau ngàm xuống đầu tay quay. Chốt 17 mm: lỗ trước ngàm xuống đầu thanh nối.",
                         "Nhỏ keo 502 chỉ ở chỗ chốt cắm trong NGÀM; tay quay và thanh nối phải quay tự do quanh chốt.",
                         "Quay thử bánh răng chủ động: 2 ngàm phải khép mở song song, không kẹt."]))
    return S


# ------------------------------------------------------------------ dung hinh
FONT = "C:/Windows/Fonts/arial.ttf"
FONTB = "C:/Windows/Fonts/arialbd.ttf"


def font(sz, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, sz)


def centers(P, names):
    return {n: P[n]["t"].reshape(-1, 3).mean(0) for n in names}


class Builder:
    def __init__(self):
        t = time.time()
        self.P = G.build()
        print("dung mo hinh", round(time.time() - t, 1), "s")
        self.S = MR.Scene(self.P)
        self.steps = steps(self.P)
        self.groups = {}
        self.thumbs = {}

    def pts(self, names, offs=None):
        out = []
        for n in names:
            v = self.P[n]["t"].reshape(-1, 3)[::3]
            out.append(v)
            if offs and n in offs:
                out.append(v + offs[n])
        return np.concatenate(out)

    def plan(self):
        """Gan cho moi buoc: canh nen (old), chi tiet moi + do dich thao roi."""
        installed = []
        for i, st in enumerate(self.steps):
            moves = list(st["new"])
            if "mount" in st:
                gp = self.groups[st["mount"]]
                moves = [(n, st["gdir"]) for n in gp] + moves
                st["callout_skip"] = set(gp)
            if "group" in st:
                g = self.groups.setdefault(st["group"], [])
                old = list(g)
                g += [n for n, _ in moves]
            else:
                old = list(installed)
                installed += [n for n, _ in moves]
            st["old"], st["moves"] = old, moves
            st["final_installed"] = list(installed)
            names = [n for n, _ in moves]
            foc = st.get("focus") or names
            offs = {n: o for n, o in moves}
            st["focus_pts"] = self.pts(set(foc) | set(names), offs)
            st["n"] = i + 1

    def frame(self, st, t, size, arrows=True):
        items = []
        ghost = set(st.get("ghost", []))
        hide = {"Board", "Base", "Waist", "wood0", "wood1", "wood2", "wood3"} if st["n"] >= 12 else set()
        for n in st["old"]:
            if n in hide:
                continue
            items.append((n, (0, 0, 0), "ghost" if n in ghost else "old"))
        arr = []
        for n, o in st["moves"]:
            off = np.asarray(o, float) * (1 - t)
            items.append((n, off, "ghost" if n in ghost else "new"))
            grp = st.get("callout_skip", ())
            lead = n == (st["moves"][0][0] if grp else None)
            want = (self.P[n]["kind"] == "screw" and n not in grp) or lead or \
                (n not in grp and n in ("servo_J1", "servo_J2", "servo_J3", "servo_J4", "servo_J5", "servo_J6"))
            if arrows and np.linalg.norm(o) > 1 and want:
                c = self.P[n]["t"].reshape(-1, 3)
                c = c.mean(0)
                if t < 0.99:
                    arr.append((c + off + 0.15 * np.asarray(o), c + 0.25 * np.asarray(o)))
        return self.S.render(items, st["view"], st["focus_pts"], arrows=arr, size=size)

    def thumb(self, key, name):
        if key in self.thumbs:
            return self.thumbs[key]
        P = self.P
        v = V(-45, 28)
        if P[name]["kind"] == "screw" and P[name]["d"] is not None:
            d = P[name]["d"]
            side = np.cross(d, UP if abs(d @ UP) < 0.9 else FW)
            v = side / np.linalg.norm(side) - 0.35 * d + 0.25 * UP
        im = self.S.render([(name, (0, 0, 0), "new")], v, P[name]["t"].reshape(-1, 3), size=(240, 240),
                           margin=1.25)
        self.thumbs[key] = im
        return im

    # -------------------------------------------------------------- trang PDF
    def page_step(self, st, N):
        W_, H_ = 1754, 1240
        pg = Image.new("RGB", (W_, H_), "white")
        d = ImageDraw.Draw(pg)
        # tieu de
        d.rounded_rectangle((40, 30, 250, 125), 18, fill=(29, 78, 137))
        d.text((145, 77), f"{st['n']}", font=font(70, True), fill="white", anchor="mm")
        d.text((275, 45), "BƯỚC " + str(st["n"]), font=font(26, True), fill=(120, 130, 140))
        d.text((275, 78), st["t"], font=font(40, True), fill=(25, 30, 35))
        d.text((W_ - 40, 45), f"{st['n']} / {N}", font=font(24), fill=(140, 140, 140), anchor="ra")
        # khung chi tiet can
        cnt = {}
        for n, _ in st["moves"]:
            if n in st.get("callout_skip", ()):
                continue
            k = ptype(n)
            cnt.setdefault(k, [0, n])
            cnt[k][0] += 1
        items = list(cnt.items())
        rows = (len(items) + 2) // 3
        box_h = 58 + rows * 182
        d.rounded_rectangle((40, 150, 470, 150 + box_h), 16, outline=(29, 78, 137), width=4, fill=(244, 248, 252))
        d.text((60, 162), "Cần chuẩn bị", font=font(26, True), fill=(29, 78, 137))
        for i, (k, (q, n)) in enumerate(items):
            x = 52 + (i % 3) * 140
            y = 200 + (i // 3) * 182
            im = self.thumb(k, n).resize((128, 128))
            pg.paste(im, (x + 3, y))
            d.text((x + 132, y + 2), f"×{q}", font=font(28, True), fill=(200, 30, 30), anchor="ra")
            for j, ln in enumerate(wrap(LABEL.get(k, k), font(15, True), 134)[:3]):
                d.text((x + 67, y + 130 + 17 * j), ln, font=font(15, True), fill=(30, 30, 30), anchor="ma")
        # ket qua (cot trai, phia duoi)
        res = self.frame(st, 1.0, (430, 330), arrows=False)
        rx, ry = 40, 990 - 330
        pg.paste(res, (rx, ry))
        d.rectangle((rx, ry, rx + 430, ry + 330), outline=(29, 78, 137), width=3)
        d.rectangle((rx, ry, rx + 140, ry + 36), fill=(29, 78, 137))
        d.text((rx + 70, ry + 18), "Kết quả", font=font(22, True), fill="white", anchor="mm")
        # hinh chinh (thao roi + mui ten)
        main = self.frame(st, 0.0, (1224, 850))
        pg.paste(main, (W_ - 40 - 1224, 140))
        # ghi chu
        y = 1015
        d.line((40, y - 12, W_ - 40, y - 12), fill=(210, 215, 222), width=2)
        for ln in st["notes"]:
            red = ln.startswith("QUAN TRỌNG") or "KHÔNG" in ln
            d.text((50, y), "•", font=font(26, True), fill=(29, 78, 137))
            d.text((78, y), ln, font=font(25, red), fill=(190, 30, 30) if red else (35, 40, 45))
            y += 40
        d.text((W_ - 40, H_ - 30), f"GIF động của bước này: out/huong_dan_lap/gif/buoc_{st['n']:02d}.gif",
               font=font(18), fill=(150, 150, 150), anchor="rd")
        return pg

    def gif(self, st):
        frames, durs = [], []
        size = (900, 675)

        def cap(im):
            d = ImageDraw.Draw(im)
            d.rectangle((0, 0, size[0], 54), fill=(29, 78, 137))
            d.text((16, 27), f"Bước {st['n']}: {st['t']}", font=font(26, True), fill="white", anchor="lm")
            return im
        n = 18
        for i in range(n + 1):
            t = i / n
            e = 0.5 - 0.5 * math.cos(math.pi * t)
            frames.append(cap(self.frame(st, e, size, arrows=True)))
            durs.append(900 if i == 0 else 70)
        frames.append(cap(self.frame(st, 1.0, size, arrows=False)))
        durs.append(1600)
        p = [f.convert("P", palette=Image.ADAPTIVE, colors=200) for f in frames]
        p[0].save(os.path.join(GIFD, f"buoc_{st['n']:02d}.gif"), save_all=True, append_images=p[1:],
                  duration=durs, loop=0, optimize=True)


def wrap(text, fnt, width):
    words, lines, cur = text.split(), [], ""
    for w in words:
        t = (cur + " " + w).strip()
        if fnt.getlength(t) <= width:
            cur = t
        else:
            lines.append(cur)
            cur = w
    lines.append(cur)
    return lines


# ------------------------------------------------------------------ trang bia, chuan bi, thuoc 1:1, ket thuc
def page_cover(B):
    W_, H_ = 1754, 1240
    pg = Image.new("RGB", (W_, H_), "white")
    d = ImageDraw.Draw(pg)
    all_items = [(n, (0, 0, 0), "new") for n in B.P]
    im = B.S.render(all_items, V(-55, 22), B.pts(list(B.P)), size=(1100, 1000), margin=1.05)
    pg.paste(im, (620, 140))
    d.rectangle((0, 0, 560, H_), fill=(29, 78, 137))
    d.text((50, 120), "SÁCH HƯỚNG DẪN", font=font(34, True), fill=(190, 210, 235))
    d.text((50, 170), "LẮP RÁP", font=font(80, True), fill="white")
    d.text((50, 270), "Cánh tay robot", font=font(52, True), fill="white")
    d.text((50, 335), "6 bậc tự do", font=font(52, True), fill="white")
    y = 470
    for ln in ["3 × MG996R (J1 đế, J2 vai, J3 khuỷu)", "3 × MG90S (J4, J5 cổ tay, J6 kẹp)",
               "Phần thân theo thiết kế Mad Scientist", "Cổ tay + tay kẹp song song mới",
               "Vỏ bọc servo vai và khuỷu"]:
        d.text((50, y), "• " + ln, font=font(26), fill=(225, 235, 245))
        y += 46
    d.text((50, H_ - 140), f"{len(B.steps)} bước lắp", font=font(30, True), fill="white")
    d.text((50, H_ - 95), "GIF động từng bước: out/huong_dan_lap/gif/", font=font(20), fill=(190, 210, 235))
    return pg


def page_prep():
    W_, H_ = 1754, 1240
    pg = Image.new("RGB", (W_, H_), "white")
    d = ImageDraw.Draw(pg)
    d.text((40, 40), "Trước khi lắp", font=font(48, True), fill=(29, 78, 137))
    blocks = [
        ("1. Đưa cả 6 servo về 90°", [
            "Nạp sketch set_90 cho ESP32-S3 (thư mục firmware/arduino/set_90), cắm từng servo vào cho chạy về 90°.",
            "Chỉ gắn horn khi servo đang ở 90°. Nếu gắn lệch, robot sẽ không thẳng ở tư thế giữa.",
            "Cấp điện cho servo từ mạch hạ áp 6.0V, KHÔNG cắm thẳng 12V (xem DANH_SACH_MUA_SAM)."]),
        ("2. Lỗ vít trên chi tiết in", [
            "Lỗ in ra nhỏ hơn thiết kế 0.3–0.5 mm, nên: lỗ 'M3' dùng vít M2.5, lỗ tai J5 dùng vít M1.6 (xem bảng 1:1).",
            "Riêng Part B và bánh răng chủ động bản in lại đã bù độ co: tai J6 vặn thẳng vít M2, không cần hơ nóng.",
            "Lỗ mồi (lỗ tịt): VẶN bằng tua vít cho vít tự tạo ren. Vít kẹt ngay đầu lỗ: kẹp vít bằng kìm, hơ trên bật lửa",
            "3–5 giây rồi vặn từ từ, để nguội 1 phút mới siết. Lỗ xuyên (vít chỉ đi qua): vít lọt dễ là ĐÚNG.",
            "Vít xoay trơn không bám: nhét tăm tre + 1 giọt keo 502 vào lỗ, chờ khô rồi bắt lại. Gỡ sạch support trong khoang servo."]),
        ("3. Cắt chốt và horn", [
            "Duỗi thẳng kẹp giấy thép, cắt 6 đoạn: 2 đoạn dài 10 mm, 2 đoạn 12 mm, 2 đoạn 17 mm.",
            "Cắt ngắn horn 2 cánh của servo J4 còn tổng dài ≤ 22 mm."]),
        ("4. Dụng cụ", [
            "Tua vít PH0 (vít M1.6, M2) và PH1 (vít M2.5), tua vít dài cán nhỏ cho vít J4, kìm mỏ nhọn, bật lửa, keo 502."]),
        ("5. Quy ước trong sách", [
            "Chi tiết màu đậm, viền đen = chi tiết lắp ở bước đó. Chi tiết màu nhạt = đã lắp từ trước.",
            "Mũi tên đỏ nét đứt = hướng đưa chi tiết vào. Khung 'Kết quả' = hình sau khi lắp xong bước.",
            "Mọi vít đều vặn thẳng vào lỗ mồi trong nhựa, KHÔNG dùng đai ốc. Vặn vừa chặt, đừng quá tay làm toét lỗ."]),
    ]
    y = 130
    for title, lines in blocks:
        d.text((40, y), title, font=font(30, True), fill=(25, 30, 35))
        y += 46
        for ln in lines:
            red = "KHÔNG" in ln
            d.text((70, y), "• " + ln, font=font(24, red), fill=(190, 30, 30) if red else (45, 50, 55))
            y += 38
        y += 18
    return pg


def page_ruler():
    """Thuoc vit ti le 1:1 (in o 100%)."""
    W_, H_ = 1754, 1240
    mm = 150 / 25.4
    pg = Image.new("RGB", (W_, H_), "white")
    d = ImageDraw.Draw(pg)
    d.text((40, 40), "Bảng so vít tỉ lệ 1:1", font=font(48, True), fill=(29, 78, 137))
    d.text((40, 105), "In trang này ở tỉ lệ 100% (tắt 'Fit to page'), đặt con vít lên hình để kiểm tra đúng cỡ. "
                      "Thước kiểm tra bên dưới phải dài đúng 100 mm.", font=font(22), fill=(80, 80, 80))
    rows = [("M2.5 × 8", 2.5, 8, 5, "tai J1, chốt xoay J5"), ("M2.5 × 10", 2.5, 10, 8, "tai J2, J3"),
            ("M2.5 × 16", 2.5, 16, 1, "trục bánh răng bị động"), ("M1.6 × 8", 1.6, 8, 2, "tai J5"),
            ("M2 × 6", 2, 6, 6, "horn J4, J5, J6 (đã có)"),
            ("M2 × 8", 2, 8, 4, "horn J1, tai J6 (đã có)"), ("M2 × 10", 2, 10, 6, "horn J2, J3, tai J4 (đã có)")]
    x0, y = 120, 200
    for lab, dia, L, q, use in rows:
        hw, hh = dia * 0.95 * mm, dia * 0.65 * mm
        cy = y + 25
        d.rectangle((x0, cy - hw, x0 + hh, cy + hw), fill=(120, 125, 135))
        d.rectangle((x0 + hh, cy - dia / 2 * mm, x0 + hh + L * mm, cy + dia / 2 * mm), fill=(160, 165, 175))
        pitch = {2.5: 0.45, 1.6: 0.35}.get(dia, 0.4)
        for k in range(int(L / pitch)):
            xx = x0 + hh + k * pitch * mm
            d.line((xx, cy - dia / 2 * mm, xx + 1.5, cy + dia / 2 * mm), fill=(110, 115, 125))
        d.text((x0 + 170, cy), lab, font=font(30, True), fill=(25, 30, 35), anchor="lm")
        d.text((x0 + 340, cy), f"cần {q} con", font=font(26, True), fill=(190, 30, 30), anchor="lm")
        d.text((x0 + 520, cy), use, font=font(24), fill=(70, 75, 80), anchor="lm")
        y += 80
    # long den
    for i, (lab, di, do) in enumerate((("Long đen M3", 3.2, 7), ("Long đen M2.5", 2.7, 6), ("Long đen M2", 2.2, 5))):
        cx, cy = x0 + 30 + i * 360, y + 30
        d.ellipse((cx - do / 2 * mm, cy - do / 2 * mm, cx + do / 2 * mm, cy + do / 2 * mm), fill=(160, 165, 175))
        d.ellipse((cx - di / 2 * mm, cy - di / 2 * mm, cx + di / 2 * mm, cy + di / 2 * mm), fill="white")
        d.text((cx + 40, cy), lab, font=font(26, True), fill=(25, 30, 35), anchor="lm")
    # thuoc 100 mm
    yy = H_ - 130
    d.line((120, yy, 120 + 100 * mm, yy), fill="black", width=3)
    for k in range(0, 101):
        h = 22 if k % 10 == 0 else (14 if k % 5 == 0 else 8)
        d.line((120 + k * mm, yy, 120 + k * mm, yy - h), fill="black", width=2 if k % 10 == 0 else 1)
        if k % 10 == 0:
            d.text((120 + k * mm, yy + 8), str(k), font=font(18), fill="black", anchor="ma")
    d.text((120 + 100 * mm + 20, yy), "mm (thước kiểm tra 100 mm)", font=font(20), fill=(80, 80, 80), anchor="lm")
    return pg


def page_final(B):
    W_, H_ = 1754, 1240
    pg = Image.new("RGB", (W_, H_), "white")
    d = ImageDraw.Draw(pg)
    d.text((40, 40), "Hoàn thành! Kiểm tra trước khi chạy", font=font(46, True), fill=(29, 78, 137))
    im = B.S.render([(n, (0, 0, 0), "new") for n in B.P], V(110, 20), B.pts(list(B.P)), size=(760, 900),
                    margin=1.05)
    pg.paste(im, (W_ - 800, 120))
    lines = [
        ("Đi dây", ["Gom 6 dây servo chạy dọc cánh tay về lỗ ở thành đế (luồn trong ống nhựa của bạn).",
                    "Chừa một vòng dây dư ở khuỷu, ở vai và chỗ xuống đế để khớp quay không kéo căng dây.",
                    "Quay tay hết hành trình bằng tay (chưa cấp điện) để chắc dây không kẹt."]),
        ("Lần cấp điện đầu tiên", ["Chỉnh mạch hạ áp đúng 6.0V bằng VOM TRƯỚC khi cắm servo.",
                                   "Cắm từng servo, cho chạy về 90°: robot phải đứng đúng tư thế như hình bên.",
                                   "Nếu một khớp lệch, tháo horn, xoay 1 răng rồi gắn lại."]),
        ("Giới hạn phần mềm", ["J6 (kẹp): từ +40° (mở hết) tới khoảng −33° (gần chạm). KHÔNG để kẹp ép cứng lâu.",
                               "Tải gắp khuyên dùng ≤ 40 g, tối đa 50 g.",
                               "Cho các khớp chạy chậm (≤ ~60°/giây), tránh giữ tay duỗi thẳng ra xa quá lâu."]),
    ]
    y = 140
    for t, ls in lines:
        d.text((40, y), t, font=font(30, True), fill=(25, 30, 35))
        y += 46
        for ln in ls:
            red = "KHÔNG" in ln or "TRƯỚC" in ln
            for k, part in enumerate(wrap(ln, font(23, red), 860)):
                d.text((70, y), ("• " if k == 0 else "  ") + part, font=font(23, red),
                       fill=(190, 30, 30) if red else (45, 50, 55))
                y += 36
        y += 24
    return pg


if __name__ == "__main__":
    only_pdf = "--no-gif" in sys.argv
    B = Builder()
    B.plan()
    N = len(B.steps)
    pages = [page_cover(B), page_prep(), page_ruler()]
    for st in B.steps:
        t = time.time()
        pages.append(B.page_step(st, N))
        if not only_pdf:
            B.gif(st)
        print(f"buoc {st['n']:2d}/{N}: {st['t']}  ({time.time() - t:.1f}s)")
    pages.append(page_final(B))
    pages[0].save(PDF, save_all=True, append_images=pages[1:], resolution=150, quality=88)
    print("Da luu", PDF, round(os.path.getsize(PDF) / 1e6, 1), "MB")
