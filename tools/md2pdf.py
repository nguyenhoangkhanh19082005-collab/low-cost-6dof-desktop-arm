import re, sys
from reportlab.lib.pagesizes import A4
from reportlab.lib import colors
from reportlab.lib.units import mm
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import (SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle,
                                Preformatted, KeepTogether, HRFlowable)
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

F = "C:/Windows/Fonts/"
pdfmetrics.registerFont(TTFont("Ar", F + "arial.ttf"))
pdfmetrics.registerFont(TTFont("ArB", F + "arialbd.ttf"))
pdfmetrics.registerFont(TTFont("ArI", F + "ariali.ttf"))
pdfmetrics.registerFont(TTFont("ArBI", F + "arialbi.ttf"))
pdfmetrics.registerFont(TTFont("Mono", F + "consola.ttf"))
from reportlab.pdfbase.pdfmetrics import registerFontFamily
registerFontFamily("Ar", normal="Ar", bold="ArB", italic="ArI", boldItalic="ArBI")

INK = colors.HexColor("#1f2933")
ACC = colors.HexColor("#1d4e89")
GRID = colors.HexColor("#c9d1d9")
HEAD = colors.HexColor("#e8eef5")
TAGS = {"✅": ("ĐÃ CÓ", "#2e7d32"), "🔴": ("BẮT BUỘC", "#c62828"),
        "🟡": ("NÊN CÓ", "#b7791f"), "⚪": ("TÙY CHỌN", "#6b7280")}

base = ParagraphStyle("b", fontName="Ar", fontSize=9.5, leading=13, textColor=INK)
cell = ParagraphStyle("c", parent=base, fontSize=8.6, leading=11.2)
cellh = ParagraphStyle("ch", parent=cell, fontName="ArB")
h1 = ParagraphStyle("h1", parent=base, fontName="ArB", fontSize=17, leading=22, textColor=ACC, spaceAfter=6)
h2 = ParagraphStyle("h2", parent=base, fontName="ArB", fontSize=12.5, leading=16, textColor=ACC,
                    spaceBefore=10, spaceAfter=5)
quote = ParagraphStyle("q", parent=base, fontSize=8.8, leading=12, textColor=colors.HexColor("#52606d"),
                       leftIndent=8, borderPadding=(4, 6, 4, 6), backColor=colors.HexColor("#f4f6f8"))
lst = ParagraphStyle("l", parent=base, leftIndent=14, bulletIndent=2)


def inline(t, tag_cell=False):
    t = t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    t = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", t)
    t = re.sub(r"`(.+?)`", r'<font name="Mono" size="8">\1</font>', t)
    for e, (w, c) in TAGS.items():
        t = t.replace(e, f'<font name="ArB" color="{c}">{w}</font>' if tag_cell or t.strip() == e
                      else f'<font name="ArB" color="{c}">[{w}]</font>')
    t = t.replace("·", "  ·  ")
    return t.strip()


def make_table(rows, width):
    hdr = [c.strip() for c in rows[0]]
    body = [[c.strip() for c in r] for r in rows[2:]]
    n = len(hdr)
    tagcol = hdr[0] == ""
    if tagcol:
        hdr[0] = "Mức"
    data = [[Paragraph(inline(h), cellh) for h in hdr]]
    for r in body:
        r = (r + [""] * n)[:n]
        data.append([Paragraph(inline(c, tag_cell=(i == 0 and tagcol)), cell) for i, c in enumerate(r)])
    # do rong cot theo do dai noi dung
    lens = [max(len(re.sub(r"\*|`", "", (r + [""] * n)[i])) for r in [rows[0]] + body) for i in range(n)]
    lens = [min(max(l, 9), 70) for l in lens]
    if tagcol:
        lens[0] = 0
    tot = sum(lens)
    rest = width - (19 * mm if tagcol else 0)
    cw = [rest * l / tot for l in lens]
    if tagcol:
        cw[0] = 19 * mm
    t = Table(data, colWidths=cw, repeatRows=1)
    st = [("GRID", (0, 0), (-1, -1), 0.4, GRID), ("BACKGROUND", (0, 0), (-1, 0), HEAD),
          ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 3),
          ("BOTTOMPADDING", (0, 0), (-1, -1), 3), ("LEFTPADDING", (0, 0), (-1, -1), 4),
          ("RIGHTPADDING", (0, 0), (-1, -1), 4)]
    for i in range(1, len(data)):
        if i % 2 == 0:
            st.append(("BACKGROUND", (0, i), (-1, i), colors.HexColor("#fafbfc")))
    t.setStyle(TableStyle(st))
    return t


def build(src, dst, title):
    lines = open(src, encoding="utf-8").read().split("\n")
    doc = SimpleDocTemplate(dst, pagesize=A4, leftMargin=15 * mm, rightMargin=15 * mm,
                            topMargin=14 * mm, bottomMargin=14 * mm, title=title, author="")
    W = A4[0] - 30 * mm
    story = []
    i = 0
    pending_head = None
    while i < len(lines):
        L = lines[i]
        if L.startswith("```"):
            j = i + 1
            while not lines[j].startswith("```"):
                j += 1
            pre = Preformatted("\n".join(lines[i + 1:j]), ParagraphStyle(
                "pre", fontName="Mono", fontSize=8.3, leading=10.5, textColor=INK,
                backColor=colors.HexColor("#f4f6f8"), borderPadding=6, leftIndent=6))
            story += [KeepTogether([x for x in (pending_head, Spacer(1, 4), pre) if x is not None]), Spacer(1, 8)]
            pending_head = None
            i = j + 1
            continue
        if L.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                rows.append(lines[i].strip().strip("|").split("|"))
                i += 1
            t = make_table(rows, W)
            story.append(KeepTogether([pending_head, t]) if pending_head else t)
            pending_head = None
            story.append(Spacer(1, 4))
            continue
        s = L.strip()
        if not s:
            i += 1
            continue
        if pending_head:
            story.append(pending_head)
            pending_head = None
        if s.startswith("# "):
            story.append(Paragraph(inline(s[2:]), h1))
            story.append(HRFlowable(width="100%", thickness=1.2, color=ACC, spaceAfter=6))
        elif s.startswith("### "):
            pending_head = Paragraph(inline(s[4:]), ParagraphStyle("h3", parent=h2, fontSize=10.5, leading=14,
                                                                     spaceBefore=6, spaceAfter=3, textColor=INK))
        elif s.startswith("## "):
            pending_head = Paragraph(inline(s[3:]), h2)
        elif s.startswith(">"):
            story.append(Paragraph(inline(s.lstrip("> ")), quote))
            story.append(Spacer(1, 2))
        elif s == "---":
            story.append(Spacer(1, 4))
        elif re.match(r"^\d+\.\s", s):
            n, rest = s.split(".", 1)
            story.append(Paragraph(inline(rest), lst, bulletText=n + "."))
        elif s:
            story.append(Paragraph(inline(s), base))
            story.append(Spacer(1, 3))
        i += 1
    if pending_head:
        story.append(pending_head)

    def foot(c, d):
        c.saveState()
        c.setFont("Ar", 7.5)
        c.setFillColor(colors.HexColor("#8a94a0"))
        c.drawString(15 * mm, 8 * mm, title)
        c.drawRightString(A4[0] - 15 * mm, 8 * mm, f"Trang {d.page}")
        c.restoreState()
    doc.build(story, onFirstPage=foot, onLaterPages=foot)


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as f:
        heading = next((ln[2:].strip() for ln in f if ln.startswith("# ")), "robot6dof")
    build(sys.argv[1], sys.argv[2], heading)
