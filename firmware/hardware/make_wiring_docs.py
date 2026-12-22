"""Wiring documentation for the robot6dof controller board (perfboard, resistors only).

Draws, from the pin assignment in firmware/include/config.h:
  1. block diagram (mains -> 12 V supply -> buck -> board -> servos, laptop -> ESP32-S3)
  2. schematic
  3. perfboard, component side
  4. perfboard, solder side (mirrored), every connection
  5. parts list, soldering order and checks

Output: firmware/hardware/out/*.png and SO_DO_MACH_DIEN_ROBOT_6DOF.pdf at the repository root.
The board has no capacitors on purpose: the user has none. The ESP32-S3 is powered from USB, so a
servo current surge on the 6 V rail cannot reset it.

    python firmware/hardware/make_wiring_docs.py
"""
from __future__ import annotations

import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(HERE, "out")
PDF = os.path.join(ROOT, "SO_DO_MACH_DIEN_ROBOT_6DOF.pdf")

plt.rcParams["font.family"] = "Arial"

# ---------------------------------------------------------------- circuit (matches config.h)
SERVOS = [  # name, joint, servo model, GPIO
    ("J1", "đế", "MG996R", 11), ("J2", "vai", "MG996R", 12), ("J3", "khuỷu", "MG996R", 13),
    ("J4", "xoay cổ tay", "MG90S", 14), ("J5", "gập cổ tay", "MG90S", 15), ("J6", "kẹp", "MG90S", 16),
]
R_SERIES = "330 Ω"     # 220 Ω - 1 kΩ also fine
R_PULL = "10 kΩ"
R_TOP, R_BOT = "10 kΩ", "3,3 kΩ"
VBUS_GPIO = 10

# ESP32-S3-DevKitC-1, header J1 (pin 1 at the antenna end, USB connectors at the other end)
J1 = ["3V3", "3V3", "RST", "4", "5", "6", "7", "15", "16", "17", "18", "8", "3", "46",
      "9", "10", "11", "12", "13", "14", "5V", "GND"]

# ---------------------------------------------------------------- perfboard geometry (holes)
NC, NR = 30, 24                     # 9 x 7 cm perfboard: 30 x 24 holes, 2.54 mm pitch
J1_COL = 2                          # left header of the ESP32 board
J1_ROW0 = 2                         # J1 pin 1 sits in row 2
SERVO_ROWS = [3, 6, 9, 12, 15, 18]  # J1..J6
C_WIRE, C_RS0, C_RS1, C_SIG, C_VP, C_GND = 15, 17, 21, 25, 26, 27
C_PULL = 16
C_GRAIL = 14                        # small GND rail for the pull-downs and the divider
VP_ROWS = (2, 22)                   # +6 V bus, column 26
GND_ROWS = (2, 24)                  # GND bus, column 27
DIV_ROW = 21
PWR_VP, PWR_GND = (C_VP, 22), (C_GND, 23)


def j1_row(gpio_or_name) -> int:
    return J1_ROW0 + J1.index(str(gpio_or_name))


# colours
COL_WIRE = {"J1": "#d62728", "J2": "#ff7f0e", "J3": "#bcbd22", "J4": "#2ca02c", "J5": "#17becf",
            "J6": "#9467bd", "VBUS": "#e377c2", "GND": "#222222"}
BLUE = "#1d4e89"
GREY = "#8a8f98"


# ---------------------------------------------------------------- page helpers
def page(title, subtitle=""):
    fig = plt.figure(figsize=(11.69, 8.27), dpi=150)
    fig.patch.set_facecolor("white")
    fig.text(0.04, 0.955, title, fontsize=21, fontweight="bold", color=BLUE, va="top")
    if subtitle:
        fig.text(0.04, 0.905, subtitle, fontsize=11.5, color="#555", va="top")
    fig.text(0.96, 0.02, "robot6dof · sơ đồ mạch điều khiển", fontsize=8, color="#999", ha="right")
    return fig


def note_box(fig, x, y, w, lines, title=None, color="#fff4e5", edge="#e8a33d", size=10.5):
    ax = fig.add_axes([x, y, w, 0.01])
    ax.axis("off")
    txt = ("$\\bf{" + title.replace(" ", "\\ ") + "}$\n" if title else "") + "\n".join(lines)
    fig.text(x + 0.008, y, txt, fontsize=size, va="top", ha="left", linespacing=1.45,
             bbox=dict(boxstyle="round,pad=0.6", fc=color, ec=edge, lw=1.2), wrap=True)


def resistor(ax, x0, y0, x1, y1, label, w=0.32, fc="white", lw=1.6, fs=10, side=1):
    """IEC resistor between two points (horizontal or vertical)."""
    import numpy as np
    p0, p1 = np.array([x0, y0]), np.array([x1, y1])
    d = p1 - p0
    L = np.linalg.norm(d)
    u = d / L
    body = min(1.4, L * 0.55)
    a, b = p0 + u * (L - body) / 2, p0 + u * (L + body) / 2
    ax.plot([p0[0], a[0]], [p0[1], a[1]], color="k", lw=lw)
    ax.plot([b[0], p1[0]], [b[1], p1[1]], color="k", lw=lw)
    if abs(u[0]) > 0.5:
        ax.add_patch(Rectangle((min(a[0], b[0]), a[1] - w / 2), body, w, fc=fc, ec="k", lw=lw, zorder=3))
        ax.text((a[0] + b[0]) / 2, a[1] + side * (w / 2 + 0.12), label, ha="center",
                va="bottom" if side > 0 else "top", fontsize=fs)
    else:
        ax.add_patch(Rectangle((a[0] - w / 2, min(a[1], b[1])), w, body, fc=fc, ec="k", lw=lw, zorder=3))
        ax.text(a[0] + side * (w / 2 + 0.12), (a[1] + b[1]) / 2, label, ha="left" if side > 0 else "right",
                va="center", fontsize=fs)


def gnd(ax, x, y, s=0.22):
    ax.plot([x, x], [y, y - s], color="k", lw=1.6)
    for i, k in enumerate((1.0, 0.65, 0.3)):
        ax.plot([x - s * k, x + s * k], [y - s - i * 0.09] * 2, color="k", lw=1.6)


def dot(ax, x, y, r=0.07):
    ax.add_patch(Circle((x, y), r, color="k", zorder=5))


# ---------------------------------------------------------------- page 1: block diagram
def page_blocks():
    fig = page("1. Sơ đồ khối và đường nguồn",
               "Nguồn servo và nguồn ESP32-S3 tách riêng, chỉ nối chung GND. Không có tụ lọc: xem ghi chú bên dưới.")
    ax = fig.add_axes([0.03, 0.30, 0.94, 0.58])
    ax.set_xlim(0, 30)
    ax.set_ylim(0, 14)
    ax.axis("off")

    def block(x, y, w, h, title, lines, fc, ec):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.15", fc=fc, ec=ec, lw=2))
        ax.text(x + w / 2, y + h - 0.45, title, ha="center", va="top", fontsize=12.5, fontweight="bold")
        ax.text(x + w / 2, y + h - 1.25, "\n".join(lines), ha="center", va="top", fontsize=9.5,
                linespacing=1.4)

    block(0.3, 8.6, 4.6, 3.6, "Ổ điện 220 V", ["L (pha), N (trung tính)", "PE (tiếp địa)"], "#f2f2f2", "#888")
    block(6.6, 8.6, 5.4, 3.6, "Nguồn tổ ong", ["12 V 20 A", "cọc V+ / V−", "cọc L, N, PE phía 220 V"],
          "#fde9e7", "#d9534f")
    block(13.8, 8.6, 5.4, 3.6, "Mạch hạ áp (buck)", ["IN+ / IN− : 12 V", "OUT+ / OUT− : 6,0 V",
                                                     "chỉnh 6,0 V TRƯỚC khi nối"], "#fff4e5", "#e8a33d")
    block(21.2, 4.4, 8.4, 7.8, "Board lỗ điều khiển", ["thanh +6 V (cột 26)", "thanh GND (cột 27)",
                                                       "6 điện trở 330 Ω nối tiếp", "7 điện trở kéo xuống 10 kΩ",
                                                       "cầu chia 10 kΩ / 3,3 kΩ → GPIO10",
                                                       "6 cổng servo 3 chân", "ESP32-S3-DevKitC-1 cắm lên"],
          "#e8f1fb", BLUE)
    block(13.8, 1.0, 5.4, 3.4, "Laptop", ["USB Type-C", "(Web Serial / ROS 2)", "hoặc cốc sạc USB 5 V"],
          "#eef7ee", "#4caf50")
    block(21.2, 0.2, 8.4, 3.0, "6 servo", ["J1–J3: MG996R", "J4–J6: MG90S", "dây: nâu GND · đỏ +6 V · cam tín hiệu"],
          "#f3eefa", "#7b5ea7")

    def arrow(x0, y0, x1, y1, c, label="", lw=3.2, dy=0.25, ha="center"):
        ax.annotate("", (x1, y1), (x0, y0), arrowprops=dict(arrowstyle="-|>", color=c, lw=lw,
                                                             mutation_scale=18))
        if label:
            ax.text((x0 + x1) / 2, (y0 + y1) / 2 + dy, label, ha=ha, va="bottom", fontsize=9.5, color=c,
                    fontweight="bold")

    arrow(4.9, 10.4, 6.6, 10.4, "#555", "220 V", dy=0.35)
    arrow(12.0, 10.4, 13.8, 10.4, "#d9534f", "12 V")
    arrow(19.2, 10.4, 21.2, 10.4, "#e8a33d", "6 V")
    arrow(19.2, 2.7, 21.2, 6.2, "#4caf50", "")
    ax.text(19.0, 5.2, "USB-C\n→ ESP32", ha="right", fontsize=9.5, color="#4caf50", fontweight="bold")
    arrow(25.4, 4.4, 25.4, 3.2, BLUE, "")
    ax.text(25.7, 3.8, "3 dây / servo", fontsize=9, color=BLUE, va="center")
    ax.plot([9.3, 9.3], [8.6, 7.1], color="#d9534f", lw=1.4, ls="--")
    ax.text(9.3, 6.4, "Tuỳ chọn, nên có: công tắc\nhoặc cầu chì 10 A trên dây 12 V", ha="center",
            fontsize=8.8, color="#d9534f")

    note_box(fig, 0.04, 0.27, 0.44, [
        "• 6 V chỉ đi vào thanh +6 V của board, KHÔNG nối vào chân 5V",
        "  hay 3V3 của ESP32-S3.",
        "• ESP32-S3 lấy điện qua cổng USB-C (laptop hoặc cốc sạc).",
        "• GND của mạch hạ áp, của board và của ESP32 phải nối chung.",
        "• Mạch hạ áp: dòng liên tục ≥ 5 A (6 servo; MG996R kẹt ~2,5 A",
        "  mỗi con). Module LM2596 loại 3 A là KHÔNG đủ.",
    ], title="Quy tắc nguồn", color="#fdecea", edge="#d9534f")
    note_box(fig, 0.52, 0.27, 0.44, [
        "Mạch chạy được khi không có tụ, vì ESP32 dùng nguồn USB riêng:",
        "servo kéo dòng mạnh chỉ làm sụt đường 6 V, không reset ESP32.",
        "Để bù cho việc thiếu tụ:",
        "• dây từ mạch hạ áp tới board ngắn (< 30 cm) và to (≥ 0,75 mm²);",
        "• thanh +6 V và GND trên board dùng dây đồng trần Ø0,8–1 mm;",
        "• module hạ áp thường đã có sẵn tụ ở ngõ ra.",
        "Servo rung khi đứng yên → sau này thêm tụ 470–1000 µF / 10 V.",
    ], title="Không có tụ lọc", color="#eef4fb", edge=BLUE)
    return fig


# ---------------------------------------------------------------- page 2: schematic
def page_schematic():
    fig = page("2. Sơ đồ nguyên lý",
               "Mỗi servo: GPIO → điện trở 330 Ω → chân tín hiệu; điện trở 10 kΩ kéo tín hiệu xuống GND khi ESP32 chưa chạy.")
    ax = fig.add_axes([0.02, 0.06, 0.96, 0.83])
    ax.set_xlim(0, 34)
    ax.set_ylim(-1.5, 23.6)
    ax.set_aspect("equal")
    ax.axis("off")

    # ESP32 box
    ex0, ex1, ey0, ey1 = 1.0, 6.2, -0.4, 22.2
    ax.add_patch(FancyBboxPatch((ex0, ey0), ex1 - ex0, ey1 - ey0, boxstyle="round,pad=0.1", fc="#e8f1fb",
                                ec=BLUE, lw=2))
    ax.text((ex0 + ex1) / 2, ey1 - 0.4, "ESP32-S3\nDevKitC-1", ha="center", va="top", fontsize=12,
            fontweight="bold", color=BLUE)
    ax.text((ex0 + ex1) / 2, ey1 - 2.4, "nguồn: cổng USB-C\nchân 5V, 3V3: để trống", ha="center", va="top",
            fontsize=8.5, color="#d9534f")

    rails_x_vp, rails_x_gnd = 30.6, 32.2
    ys = [18.4, 15.85, 13.3, 10.75, 8.2, 5.65]
    for (name, joint, model, gpio), y in zip(SERVOS, ys):
        c = COL_WIRE[name]
        ax.plot([ex1, ex1 + 0.35], [y, y], color="k", lw=1.6)
        ax.text(ex1 - 0.15, y, f"GPIO{gpio}", ha="right", va="center", fontsize=10, fontweight="bold")
        ax.text(ex1 - 0.15, y - 0.5, f"J1 chân {J1.index(str(gpio)) + 1}", ha="right", va="center",
                fontsize=7.5, color="#666")
        ax.plot([ex1 + 0.35, 9.0], [y, y], color=c, lw=2)
        dot(ax, 9.0, y)
        resistor(ax, 9.0, y, 9.0, y - 1.6, R_PULL, side=1, fs=9)
        gnd(ax, 9.0, y - 1.6)
        ax.plot([9.0, 11.0], [y, y], color=c, lw=2)
        resistor(ax, 11.0, y, 15.0, y, R_SERIES, fs=9.5)
        ax.plot([15.0, 21.5], [y, y], color=c, lw=2)
        # servo connector
        bx = 21.5
        ax.add_patch(Rectangle((bx, y - 1.25), 2.4, 1.6, fc="#f3eefa", ec="#7b5ea7", lw=1.6))
        for k, (lab, yy) in enumerate((("TÍN HIỆU", y), ("+6 V", y - 0.45), ("GND", y - 0.9))):
            ax.text(bx + 0.12, yy, lab, fontsize=7.2, va="center")
        ax.text(bx + 1.2, y + 0.6, f"Servo {name} – {joint} ({model})", ha="center", fontsize=9.5,
                fontweight="bold", color=c)
        ax.plot([bx + 2.4, rails_x_vp], [y - 0.45, y - 0.45], color="#d9534f", lw=1.4)
        ax.plot([bx + 2.4, rails_x_gnd], [y - 0.9, y - 0.9], color="k", lw=1.4)
        dot(ax, rails_x_vp, y - 0.45)
        dot(ax, rails_x_gnd, y - 0.9)

    # rails
    ax.plot([rails_x_vp, rails_x_vp], [ys[-1] - 0.45, 22.0], color="#d9534f", lw=3)
    ax.plot([rails_x_gnd, rails_x_gnd], [0.0, 22.0], color="k", lw=3)
    ax.text(rails_x_vp, 22.2, "+6 V", ha="center", va="bottom", fontsize=11, fontweight="bold", color="#d9534f")
    ax.text(rails_x_gnd, 22.2, "GND", ha="center", va="bottom", fontsize=11, fontweight="bold")
    ax.text(31.4, 22.9, "từ OUT+ / OUT− mạch hạ áp", ha="center", va="bottom", fontsize=8.5, color="#555")

    # divider
    yd = 2.4
    ax.plot([ex1, ex1 + 0.35], [yd, yd], color="k", lw=1.6)
    ax.text(ex1 - 0.15, yd, f"GPIO{VBUS_GPIO}", ha="right", va="center", fontsize=10, fontweight="bold")
    ax.text(ex1 - 0.15, yd - 0.5, f"J1 chân {J1.index(str(VBUS_GPIO)) + 1}", ha="right", va="center",
            fontsize=7.5, color="#666")
    ax.plot([ex1 + 0.35, 17.0], [yd, yd], color=COL_WIRE["VBUS"], lw=2)
    dot(ax, 17.0, yd)
    resistor(ax, 17.0, yd, 17.0, 0.5, R_BOT, side=1, fs=9)
    dot(ax, 17.0, 0.5)
    ax.plot([17.0, 19.0], [yd, yd], color=COL_WIRE["VBUS"], lw=2)
    resistor(ax, 19.0, yd, 24.0, yd, R_TOP, fs=9.5)
    ax.plot([24.0, rails_x_vp], [yd, yd], color="#d9534f", lw=1.4)
    ax.plot([rails_x_vp, rails_x_vp], [yd, ys[-1] - 0.45], color="#d9534f", lw=3)
    dot(ax, rails_x_vp, ys[-1] - 0.45)
    ax.text(7.0, yd - 0.35, "Cầu chia đo điện áp servo:\n6 V → 1,49 V (an toàn tới 13 V)", fontsize=9,
            color="#a0336b", va="top")

    # ESP32 GND
    yg = 0.5
    ax.plot([ex1, rails_x_gnd], [yg, yg], color="k", lw=1.6)
    dot(ax, rails_x_gnd, yg)
    ax.text(ex1 - 0.15, yg, "GND", ha="right", va="center", fontsize=10, fontweight="bold")
    ax.text(ex1 - 0.15, yg - 0.5, "J1 chân 22", ha="right", va="center", fontsize=7.5, color="#666")
    ax.text(21.0, yg - 0.3, "GND chung: bắt buộc", fontsize=9, fontweight="bold", va="top")
    return fig


# ---------------------------------------------------------------- perfboard
def board_axes(fig, rect):
    ax = fig.add_axes(rect)
    ax.set_xlim(0.2, NC + 0.8)
    ax.set_ylim(-(NR + 0.8), -0.2)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(FancyBboxPatch((0.5, -(NR + 0.5)), NC, NR, boxstyle="round,pad=0.15", fc="#c9a96e",
                                ec="#8c6d3f", lw=1.5))
    return ax


def holes(ax, mirror, used=()):
    for c in range(1, NC + 1):
        for r in range(1, NR + 1):
            x = X(c, mirror)
            ax.add_patch(Circle((x, -r), 0.33, fc="#d9b27a" if not mirror else "#cfd3d6",
                                ec="#8c6d3f" if not mirror else "#9aa0a6", lw=0.5))
            ax.add_patch(Circle((x, -r), 0.12, fc="#5a4630", ec="none"))
    for c in range(1, NC + 1, 5):
        ax.text(X(c, mirror), -0.15, str(c), ha="center", va="bottom", fontsize=6.5, color="#333")
    for r in range(1, NR + 1):
        ax.text(X(0.25, mirror) if not mirror else X(NC + 0.75, mirror), -r, str(r), ha="center",
                va="center", fontsize=6.5, color="#333")


def X(c, mirror):
    return (NC + 1 - c) if mirror else c


def pad(ax, c, r, mirror, col="#b0b6bd", s=0.36):
    ax.add_patch(Circle((X(c, mirror), -r), s, fc=col, ec="#555", lw=0.8, zorder=4))


def bare(ax, c0, r0, c1, r1, mirror, lw=4.5):
    ax.plot([X(c0, mirror), X(c1, mirror)], [-r0, -r1], color="#9aa3ad", lw=lw, solid_capstyle="round",
            zorder=3)
    ax.plot([X(c0, mirror), X(c1, mirror)], [-r0, -r1], color="#e3e7ea", lw=lw * 0.35,
            solid_capstyle="round", zorder=3)


def wire(ax, pts, color, mirror, lw=2.6):
    xs = [X(c, mirror) for c, _ in pts]
    ys = [-r for _, r in pts]
    ax.plot(xs, ys, color="k", lw=lw + 1.4, zorder=6, solid_joinstyle="round", solid_capstyle="round")
    ax.plot(xs, ys, color=color, lw=lw, zorder=7, solid_joinstyle="round", solid_capstyle="round")
    for (c, r) in (pts[0], pts[-1]):
        ax.add_patch(Circle((X(c, mirror), -r), 0.3, fc=color, ec="k", lw=1, zorder=8))


def channel_wires():
    """Insulated wires on the solder side: (label, colour, path of (col, row))."""
    W = []
    # vertical lane (column) per wire, ordered so that no two horizontal runs share a row segment:
    # a wire leaving a pin row ends its run before another wire's landing run on that row begins
    lanes = {15: 4.5, 11: 5.5, 12: 6.5, 13: 7.5, 14: 8.5, 16: 9.5, VBUS_GPIO: 10.5}
    for (name, _j, _m, gpio), row in zip(SERVOS, SERVO_ROWS):
        r0 = j1_row(gpio)
        x_lane = lanes[gpio]
        W.append((f"GPIO{gpio} → {name}", COL_WIRE[name],
                  [(J1_COL, r0), (x_lane, r0), (x_lane, row), (C_WIRE, row)]))
    r0 = j1_row(VBUS_GPIO)
    W.append((f"GPIO{VBUS_GPIO} → cầu chia", COL_WIRE["VBUS"],
              [(J1_COL, r0), (lanes[VBUS_GPIO], r0), (lanes[VBUS_GPIO], DIV_ROW), (19, DIV_ROW)]))
    W.append(("GND ESP32 → GND", "#222222", [(J1_COL, j1_row("GND")), (C_GRAIL, j1_row("GND"))]))
    return W


def bare_traces():
    """Bare tinned wire / solder bridges on the solder side."""
    T = [((C_VP, VP_ROWS[0]), (C_VP, VP_ROWS[1]), "+6 V"), ((C_GND, GND_ROWS[0]), (C_GND, GND_ROWS[1]), "GND"),
         ((C_GRAIL, 2), (C_GRAIL, 24), "GND"), ((C_GRAIL, 24), (C_GND, 24), "GND")]
    for row in SERVO_ROWS:
        T.append(((C_WIRE, row), (C_RS0, row), ""))           # wire end + pull-down + series R
        T.append(((C_RS1, row), (C_SIG, row), ""))            # series R -> signal pin
        T.append(((C_GRAIL, row + 1), (C_PULL, row + 1), ""))  # pull-down -> GND rail
    T.append(((19, DIV_ROW), (21, DIV_ROW), ""))
    T.append(((25, DIV_ROW), (C_VP, DIV_ROW), ""))
    T.append(((C_GRAIL, DIV_ROW + 1), (20, DIV_ROW + 1), ""))
    return T


def draw_esp32(ax, mirror, outline=True):
    for k in range(22):
        pad(ax, J1_COL, J1_ROW0 + k, mirror, col="#2b2b2b" if not mirror else "#d0a93c", s=0.38)
    if outline:
        x0 = X(J1_COL, mirror)
        w = 10.2
        left = x0 - 0.9 if not mirror else x0 - w + 0.9
        ax.add_patch(FancyBboxPatch((left, -(J1_ROW0 + 22.6)), w, 23.2, boxstyle="round,pad=0.1",
                                    fc="#1f2a44", ec="#0e1424", lw=1.5, alpha=0.18 if mirror else 0.55,
                                    zorder=2 if mirror else 9))
        if not mirror:
            ax.text(left + w / 2 + 1.0, -(J1_ROW0 + 5), "ESP32-S3\nDevKitC-1\n(cắm trên\nhàng rào cái)",
                    ha="center", va="center", fontsize=9, color="white", zorder=10, fontweight="bold")
            ax.text(left + w / 2, -(J1_ROW0 + 22.3), "▼ cổng USB-C ▼", ha="center", va="center", fontsize=7.5,
                    color="white", zorder=10)
            ax.text(left + w / 2, -(J1_ROW0 - 0.45), "anten", ha="center", va="center", fontsize=7,
                    color="white", zorder=10)
    used_names = [str(s[3]) for s in SERVOS] + [str(VBUS_GPIO), "GND"]
    for k, name in enumerate(J1):
        lab = name if not name.isdigit() else f"IO{name}"
        used = name in used_names
        x = X(J1_COL, mirror) + 0.6 * (-1 if mirror else 1)
        if used:
            ax.text(x, -(J1_ROW0 + k), lab, ha="right" if mirror else "left", va="center", fontsize=7.2,
                    color="black", fontweight="bold", zorder=12,
                    bbox=dict(boxstyle="round,pad=0.12", fc="#ffe680", ec="none"))
        else:
            ax.text(x, -(J1_ROW0 + k), lab, ha="right" if mirror else "left", va="center", fontsize=6.2,
                    color="#dddddd" if not mirror else "#777", zorder=12)


def page_board_top():
    fig = page("3. Board lỗ – mặt linh kiện (nhìn từ trên)",
               "Board 9 × 7 cm, 30 × 24 lỗ, bước 2,54 mm. Cắm linh kiện theo hình, dây nối nằm ở mặt hàn (trang 4).")
    ax = board_axes(fig, [0.02, 0.07, 0.66, 0.82])
    holes(ax, False)
    draw_esp32(ax, False)
    for k in range(22):
        ax.add_patch(Circle((J1_COL + 9, -(J1_ROW0 + k)), 0.38, fc="#2b2b2b", ec="#666", lw=0.8, zorder=10,
                            alpha=0.8))
    ax.text(J1_COL + 6.6, -(J1_ROW0 + 13), "thanh rào cái J3\n(chỉ giữ mạch,\nkhông nối dây).\n"
            "Cách J1 9–10 lỗ:\nđặt thử mạch\nvào để chọn cột", ha="center", va="center", fontsize=7,
            color="white", zorder=10)
    BOX = dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.9)
    for (name, joint, model, gpio), row in zip(SERVOS, SERVO_ROWS):
        c = COL_WIRE[name]
        # series resistor (lying)
        resistor(ax, C_RS0, -row, C_RS1, -row, "", w=0.55, fc="#e7d3a3", lw=1.3)
        ax.text((C_RS0 + C_RS1) / 2, -row + 0.42, f"R{name[1]} 330 Ω", ha="center", va="bottom", fontsize=6.8)
        # pull-down (standing)
        ax.add_patch(Rectangle((C_PULL - 0.28, -(row + 1) - 0.05), 0.56, 1.1, fc="#a9c6e8", ec="k", lw=1.1,
                               zorder=5))
        ax.text(C_PULL - 0.45, -(row + 0.5), "10k", ha="right", va="center", fontsize=6.3, color="#1d4e89")
        # servo header
        for cc, pc in ((C_SIG, "#f28c28"), (C_VP, "#d62728"), (C_GND, "#6b4226")):
            ax.add_patch(Rectangle((cc - 0.42, -row - 0.42), 0.84, 0.84, fc="#222", ec="#000", zorder=5))
            ax.add_patch(Rectangle((cc - 0.14, -row - 0.14), 0.28, 0.28, fc="#e0c060", zorder=6))
            ax.plot([cc, cc], [-row + 0.45, -row + 0.85], color=pc, lw=3, zorder=6)
        ax.text(C_GND + 0.75, -row, f"Servo {name}\n{joint}", ha="left", va="center", fontsize=7.2, color=c,
                fontweight="bold", zorder=12, bbox=BOX)
    for cc, lab in ((C_SIG, "cam"), (C_VP, "đỏ"), (C_GND, "nâu")):
        ax.text(cc, -1.0, lab, ha="center", va="center", fontsize=6.6, fontweight="bold", zorder=12, bbox=BOX)
    # divider
    resistor(ax, 21, -DIV_ROW, 25, -DIV_ROW, "", w=0.55, fc="#e7d3a3", lw=1.3)
    ax.text(23, -DIV_ROW + 0.42, "R7 10 kΩ", ha="center", va="bottom", fontsize=6.8)
    ax.add_patch(Rectangle((20 - 0.28, -(DIV_ROW + 1) - 0.05), 0.56, 1.1, fc="#f2b8d6", ec="k", lw=1.1, zorder=5))
    ax.text(20.45, -(DIV_ROW + 0.5), "3,3k", ha="left", va="center", fontsize=6.3, color="#a0336b")
    # power input
    for (c, r), lab, col in ((PWR_VP, "+6 V vào\n(OUT+)", "#d62728"), (PWR_GND, "GND vào\n(OUT−)", "#222")):
        ax.add_patch(Circle((c, -r), 0.42, fc=col, ec="k", zorder=6))
        ax.text(c + 1.0 + (C_GND - c), -r, lab.replace("\n", " "), ha="left", va="center", fontsize=7.2,
                color=col, fontweight="bold", zorder=12, bbox=BOX)

    note_box(fig, 0.70, 0.86, 0.27, [
        "• R1–R6 330 Ω nằm ngang, chân ở cột 17 và 21.",
        "• 6 điện trở 10 kΩ đứng (gập 1 chân), cột 16,",
        "  hàng servo và hàng ngay dưới.",
        "• R7 10 kΩ nằm ngang cột 21–25, hàng 21;",
        "  3,3 kΩ đứng cột 20, hàng 21–22.",
        "• 6 cổng servo: hàng rào đực 3 chân,",
        "  cột 25 (cam) · 26 (đỏ) · 27 (nâu).",
        "• ESP32: 2 thanh rào cái 22 chân. Thanh J1",
        "  ở cột 2, hàng 2–23. Cổng USB hướng",
        "  ra mép dưới board.",
    ], title="Vị trí linh kiện")
    note_box(fig, 0.70, 0.40, 0.27, [
        "Đối chiếu nhãn in trên mạch ESP32 của",
        "bạn với tên chân trong hình (IO11…).",
        "Mạch khác phiên bản có thể khác thứ tự.",
        "Cắm servo: dây NÂU ra mép phải board.",
    ], title="Kiểm tra trước khi hàn", color="#fdecea", edge="#d9534f")
    return fig


def page_board_bottom():
    fig = page("4. Board lỗ – mặt hàn (lật board theo cạnh dọc, nhìn từ dưới)",
               "Hình đã lật gương: ESP32 nằm bên PHẢI. Xám bạc = dây đồng trần / cầu thiếc; màu = dây có vỏ bọc.")
    ax = board_axes(fig, [0.02, 0.07, 0.66, 0.82])
    holes(ax, True)
    draw_esp32(ax, True)
    used = set()
    for (c0, r0), (c1, r1), lab in bare_traces():
        bare(ax, c0, r0, c1, r1, True, lw=6 if lab in ("+6 V", "GND") else 4.2)
        for c in range(min(c0, c1), max(c0, c1) + 1):
            for r in range(min(r0, r1), max(r0, r1) + 1):
                used.add((c, r))
    for c, r in used:
        pad(ax, c, r, True)
    for row in SERVO_ROWS:
        for c in (C_SIG, C_VP, C_GND, C_RS0, C_RS1, C_PULL, C_WIRE):
            pad(ax, c, row, True, col="#d0a93c")
        pad(ax, C_PULL, row + 1, True, col="#d0a93c")
    for lab, col, pts in channel_wires():
        wire(ax, pts, col, True)
    BOX = dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.92)
    ax.text(X(C_VP, True) + 0.3, -1.0, "+6 V", ha="left", va="center", fontsize=7.5, color="#d62728",
            fontweight="bold", zorder=12, bbox=BOX)
    ax.text(X(C_GND, True) - 0.3, -1.0, "GND", ha="right", va="center", fontsize=7.5, fontweight="bold",
            zorder=12, bbox=BOX)
    ax.text(X(C_GRAIL, True), -1.0, "GND phụ", ha="center", va="center", fontsize=7, fontweight="bold",
            zorder=12, bbox=BOX)
    for (c, r), lab, col in ((PWR_VP, "+6 V vào", "#d62728"), (PWR_GND, "GND vào", "#222")):
        ax.add_patch(Circle((X(c, True), -r), 0.5, fc="none", ec=col, lw=2.4, zorder=9))
        ax.text(X(c, True) + 0.75, -r, lab, ha="left", va="center", fontsize=7, color=col, fontweight="bold",
                zorder=12, bbox=BOX)

    note_box(fig, 0.70, 0.86, 0.27, [
        "Dây đồng trần (xám):",
        "• cột 26 hàng 2→22: thanh +6 V;",
        "• cột 27 hàng 2→24: thanh GND;",
        "• cột 14 hàng 2→24 + hàng 24 cột 14→27:",
        "  GND phụ cho các điện trở 10 kΩ.",
        "Cầu thiếc ngắn ở mỗi hàng servo:",
        "• cột 15→17 (dây vào + 10 kΩ + 330 Ω);",
        "• cột 21→25 (330 Ω → chân tín hiệu);",
        "• hàng dưới, cột 14→16 (10 kΩ → GND).",
    ], title="Đường nối trần")
    note_box(fig, 0.70, 0.47, 0.27, [
        f"GPIO11 → J1 · GPIO12 → J2 · GPIO13 → J3",
        f"GPIO14 → J4 · GPIO15 → J5 · GPIO16 → J6",
        f"GPIO{VBUS_GPIO} → cầu chia (cột 19, hàng 21)",
        "GND ESP32 (chân 22) → GND phụ cột 14",
        "Dây mảnh có vỏ (0,2–0,3 mm²), mỗi dây",
        "hàn vào CHÂN rào cái của ESP32.",
    ], title="Dây có vỏ bọc (màu)", color="#eef4fb", edge=BLUE)
    note_box(fig, 0.70, 0.215, 0.27, [
        "Thanh +6 V (cột 26) và GND (cột 27) nằm",
        "sát nhau: hàn xong soi kỹ, không để",
        "thiếc dính sang nhau.",
    ], title="Chống chập", color="#fdecea", edge="#d9534f")
    return fig


# ---------------------------------------------------------------- page 5: parts and checks
def page_parts():
    fig = page("5. Linh kiện, thứ tự hàn và đo kiểm", "Chỉ dùng điện trở, không cần tụ hay IC.")
    rows = [
        ("Điện trở 330 Ω (220 Ω – 1 kΩ đều được)", "6", "R1–R6, nối tiếp đường tín hiệu: hạn dòng bảo vệ chân GPIO"),
        ("Điện trở 10 kΩ", "7", "6 kéo xuống (servo đứng yên khi ESP32 đang khởi động) + R7 cầu chia"),
        ("Điện trở 3,3 kΩ (hoặc 4,7 kΩ)", "1", "chân dưới cầu chia. Dùng 4,7 kΩ thì sửa kVbusDivider = (10+4.7)/4.7"),
        ("Board lỗ 9 × 7 cm (30 × 24 lỗ)", "1", "loại lỗ đơn, mỗi lỗ một pad riêng"),
        ("Hàng rào cái 1 × 22 (hoặc cắt từ thanh 1 × 40)", "2", "cắm ESP32-S3-DevKitC-1, tháo ra được"),
        ("Hàng rào đực 1 × 3", "6", "cổng cắm servo (cắt từ thanh 1 × 40)"),
        ("Dây đồng trần Ø0,8–1 mm", "~25 cm", "thanh +6 V, GND (có thể lấy lõi dây điện 1,5 mm²)"),
        ("Dây mảnh có vỏ 0,2–0,3 mm²", "~1 m", "8 dây tín hiệu và GND từ ESP32"),
        ("Dây nguồn ≥ 0,75 mm² (đỏ, đen)", "2 × 30 cm", "từ mạch hạ áp vào board"),
    ]
    ax = fig.add_axes([0.04, 0.47, 0.92, 0.40])
    ax.axis("off")
    tb = ax.table(cellText=[[a, b, c] for a, b, c in rows], colLabels=["Linh kiện", "SL", "Dùng để"],
                  colWidths=[0.36, 0.08, 0.56], loc="upper left", cellLoc="left")
    tb.auto_set_font_size(False)
    tb.set_fontsize(9.6)
    tb.scale(1, 1.55)
    for (r, c), cell in tb.get_celld().items():
        cell.set_edgecolor("#c8ced6")
        if r == 0:
            cell.set_facecolor(BLUE)
            cell.set_text_props(color="white", fontweight="bold")
    note_box(fig, 0.04, 0.44, 0.44, [
        "1. Cắm và hàn 2 thanh rào cái cho ESP32 (đặt mạch vào",
        "   trước để 2 thanh thẳng hàng, rồi mới hàn).",
        "2. Hàn 6 cổng servo 3 chân.",
        "3. Hàn 7 điện trở 10 kΩ, 6 điện trở 330 Ω, 3,3 kΩ.",
        "4. Kéo dây đồng trần: thanh +6 V, GND, GND phụ, hàng 24.",
        "5. Làm các cầu thiếc ngắn ở mỗi hàng servo.",
        "6. Hàn 8 dây có vỏ từ chân ESP32.",
        "7. Hàn 2 dây nguồn vào (+6 V hàng 22, GND hàng 23).",
    ], title="Thứ tự hàn")
    note_box(fig, 0.52, 0.44, 0.44, [
        "A. Chưa cắm ESP32, chưa cắm servo, CHƯA cấp điện:",
        "   đồng hồ thang điện trở giữa +6 V và GND: phải > 1 kΩ",
        "   (chỉ thấy cầu chia 13,3 kΩ). Gần 0 Ω là chập: sửa trước.",
        "B. Chỉnh mạch hạ áp ra 6,0 V khi CHƯA nối vào board.",
        "C. Nối nguồn vào board: đo chân giữa mỗi cổng servo = 6,0 V;",
        "   cột 19 hàng 21 (điểm cầu chia) ≈ 1,49 V.",
        "D. Cắm ESP32 (USB laptop), nạp firmware, chưa cắm servo.",
        "E. Cắm từng servo một, thử bằng digital twin ở chế độ USB.",
        f"F. Bật đo điện áp: config.h → kVbusSensePin = {VBUS_GPIO}, nạp lại.",
    ], title="Đo kiểm trước khi chạy", color="#eef7ee", edge="#4caf50")
    note_box(fig, 0.04, 0.115, 0.92, [
        "Nguồn tổ ong 220 V: đấu L, N, PE (tiếp địa) khi đã rút phích; che cọc 220 V lại; nối PE vào vỏ nguồn. "
        "Không chạm cọc 220 V khi đang cắm điện.",
    ], title="An toàn điện", color="#fdecea", edge="#d9534f")
    return fig


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    os.makedirs(OUT, exist_ok=True)
    makers = [("1_so_do_khoi", page_blocks), ("2_so_do_nguyen_ly", page_schematic),
              ("3_board_mat_linh_kien", page_board_top), ("4_board_mat_han", page_board_bottom),
              ("5_linh_kien_va_kiem_tra", page_parts)]
    pages = []
    for name, make in makers:
        fig = make()
        path = os.path.join(OUT, name + ".png")
        fig.savefig(path, dpi=150)
        plt.close(fig)
        pages.append(Image.open(path).convert("RGB"))
        print("saved", path)
    pages[0].save(PDF, save_all=True, append_images=pages[1:], resolution=150)
    print("saved", PDF)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
