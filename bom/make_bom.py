"""Build the BOM PDF (line items, sources, justifications) with the system write-up appended.

Usage:  python bom/make_bom.py [--variant full|lean]
Reads bom/bom.yaml and bom/writeup.md; writes bom/Hangar_Scan_BOM.pdf.
The lean variant drops the catwalk tier (4 scanners, brackets and survey).
"""

from __future__ import annotations

import argparse
import os
import re

import yaml
from reportlab.lib import colors
from reportlab.lib.enums import TA_RIGHT
from reportlab.lib.pagesizes import landscape, letter
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import inch
from reportlab.platypus import Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

HERE = os.path.dirname(os.path.abspath(__file__))
ss = getSampleStyleSheet()
BODY = ParagraphStyle("b", parent=ss["BodyText"], fontName="Helvetica", fontSize=7.6, leading=9.4)
SMALL = ParagraphStyle("s", parent=BODY, fontSize=7.0, leading=8.6, textColor=colors.HexColor("#333333"))
NUM = ParagraphStyle("n", parent=BODY, alignment=TA_RIGHT)
HDR = ParagraphStyle("hdr", parent=BODY, leading=19)
H1 = ParagraphStyle("h1", parent=ss["Heading1"], fontName="Helvetica-Bold", fontSize=16, spaceAfter=4)
H2 = ParagraphStyle("h2", parent=ss["Heading2"], fontName="Helvetica-Bold", fontSize=11.5, spaceBefore=10, spaceAfter=4, keepWithNext=1)
P = ParagraphStyle("p", parent=ss["BodyText"], fontName="Helvetica", fontSize=9, leading=12.2, spaceAfter=5)
ACCENT = colors.HexColor("#c8501e")


def money(x: float) -> str:
    return f"${x:,.0f}"


def footer(canvas, doc):
    canvas.saveState()
    canvas.setFont("Helvetica", 7)
    canvas.setFillColor(colors.grey)
    canvas.drawString(0.5 * inch, 0.35 * inch, "Hangar Scan Challenge submission. Prices are estimates from public sources, not quotes.")
    canvas.drawRightString(10.5 * inch, 0.35 * inch, f"Page {doc.page}")
    canvas.restoreState()


def references(groups: list) -> list[str]:
    """Numbered list of every cited source, with the full URL printed so it also works on paper."""
    out, seen = [], set()
    for g in groups:
        for it in g["items"]:
            cites = [(it["source_url"], it.get("citation") or f"{it['item']}: {it['source']}", it.get("accessed"))] if it.get("source_url") else []
            cites += [(m["url"], m["text"], m.get("accessed")) for m in it.get("more_sources", [])]
            for url, text, accessed in cites:
                if url in seen:
                    continue
                seen.add(url)
                when = f" Accessed {accessed}." if accessed else ""
                out.append(f'[{len(out) + 1}] {text.strip().rstrip(".")}. <link href="{url}" color="#c8501e">{url}</link>.{when}')
    return out


def load(variant: str) -> tuple[dict, list]:
    """BOM data and its groups for one variant; ``lean`` drops the catwalk tier and its four scanners."""
    with open(os.path.join(HERE, "bom.yaml")) as f:
        data = yaml.safe_load(f)
    groups = data["groups"]
    if variant == "lean":
        groups = [g for g in groups if not g["name"].startswith("Fixed tier")]
        for it in (it for g in groups for it in g["items"] if it["item"] == "3D laser scanner"):
            it["qty"] = 3
            it["notes"] = it["notes"].replace("4 units sit on the catwalk, 1 on the crane, 2 on the Spots.", "1 unit on the crane, 2 on the Spots.")
    return data, groups


def new_total(groups: list) -> float:
    """Total with every item bought new: ``new_unit`` replaces the primary price where a used unit is the primary."""
    return sum(it["qty"] * it.get("new_unit", it["unit"]) for g in groups for it in g["items"])


def lean_total(new: bool = False) -> float:
    """Cost of the submitted (lean) system in US dollars: primary estimate, or all new."""
    groups = load("lean")[1]
    return new_total(groups) if new else sum(it["qty"] * it["unit"] for g in groups for it in g["items"])


def build(variant: str, out: str):
    """Write the BOM PDF and return its (point, low, high) totals."""
    data, groups = load(variant)
    total = lo_t = hi_t = 0.0
    rows = [["ITEM", "MAKE AND MODEL", "QTY", "UNIT PRICE", "EXTENDED", "BASIS", "SOURCE", "NOTES"]]
    style = [("FONT", (0, 0), (-1, 0), "Helvetica-Bold", 7.2), ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
             ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#1f2328")), ("VALIGN", (0, 0), (-1, -1), "TOP"),
             ("LINEBELOW", (0, 0), (-1, -1), 0.25, colors.HexColor("#cccccc")),
             ("TOPPADDING", (0, 1), (-1, -1), 2), ("BOTTOMPADDING", (0, 1), (-1, -1), 2)]
    n_lines = n_est = 0
    for g in groups:
        r = len(rows)
        rows.append([Paragraph(f"<b>{g['name'].upper()}</b>", BODY), "", "", "", "", "", "", ""])
        style += [("SPAN", (0, r), (-1, r)), ("BACKGROUND", (0, r), (-1, r), colors.HexColor("#f1ede8"))]
        sub = slo = shi = 0.0
        for it in g["items"]:
            ext = it["qty"] * it["unit"]
            sub += ext
            slo += it["qty"] * it["range"][0]
            shi += it["qty"] * it["range"][1]
            n_lines += 1
            n_est += it["basis"].startswith("estimate")
            src = it["source"]
            if it.get("source_url"):
                src = f'<link href="{it["source_url"]}" color="#c8501e">{src}</link>'
            rows.append([Paragraph(it["item"], BODY), Paragraph(it["make_model"], BODY), Paragraph(str(it["qty"]), NUM),
                         Paragraph(f"{money(it['unit'])}<br/><font size=6.3 color='#666666'>{'new: ' + money(it['new_unit']) + '<br/>' if 'new_unit' in it else ''}{money(it['range'][0])} to {money(it['range'][1])}</font>", NUM),
                         Paragraph(money(ext), NUM), Paragraph(it["basis"], BODY), Paragraph(src, SMALL),
                         Paragraph(it["notes"].strip(), SMALL)])
        r = len(rows)
        rows.append([Paragraph(f"<b>Subtotal, {g['name'].lower()}</b>", BODY), "", "", "", Paragraph(f"<b>{money(sub)}</b>", NUM), "",
                     Paragraph(f"Range {money(slo)} to {money(shi)}", SMALL), ""])
        style += [("SPAN", (0, r), (3, r))]
        total += sub
        lo_t += slo
        hi_t += shi
    r = len(rows)
    all_new = new_total(groups)
    rows.append([Paragraph("<b>TOTAL, with used RTC360s serviced by Leica</b>", BODY), "", "", "", Paragraph(f"<b>{money(total)}</b>", NUM), "",
                 Paragraph(f"<b>Range {money(lo_t)} to {money(hi_t)}</b>", SMALL), ""])
    rows.append([Paragraph("Total with every item new", BODY), "", "", "", Paragraph(money(all_new), NUM), "", "", ""])
    style += [("SPAN", (0, r), (3, r)), ("LINEABOVE", (0, r), (-1, r), 1.0, colors.black), ("SPAN", (0, r + 1), (3, r + 1))]

    doc = SimpleDocTemplate(out, pagesize=landscape(letter), leftMargin=0.5 * inch, rightMargin=0.5 * inch,
                            topMargin=0.5 * inch, bottomMargin=0.55 * inch, title="Hangar Scan BOM")
    story = [Paragraph(data["title"] + ("" if variant == "lean" else " (variant with catwalk scanners)"), H1),
             Paragraph(("Autonomous hangar scan with three Leica RTC360 laser scanners: one on the hangar's existing overhead crane and "
                        "one on each of two Boston Dynamics Spot robots." if variant == "lean" else
                        "Autonomous hangar scan with Leica RTC360 laser scanners on the catwalk, on the existing overhead crane and on two "
                        "Boston Dynamics Spot robots.") + f" Prices in US dollars with a source or a stated basis for every line; the Notes column gives the "
                       f"cost-benefit justification for each premium item. The system write-up follows the table. Date: {data['date']}.", P)]
    head = Table([[Paragraph(f"<font size=7 color='#666666'>TOTAL, USED RTC360s SERVICED BY LEICA</font><br/><font size=16><b>{money(total)}</b></font>", HDR),
                   Paragraph(f"<font size=7 color='#666666'>TOTAL, ALL NEW</font><br/><font size=16>{money(all_new)}</font>", HDR),
                   Paragraph(f"<font size=7 color='#666666'>RANGE</font><br/><font size=12>{money(lo_t)} to {money(hi_t)}</font>", HDR),
                   Paragraph(f"<font size=7 color='#666666'>LINE ITEMS</font><br/><font size=12>{n_lines}</font>", HDR),
                   Paragraph(f"<font size=7 color='#666666'>ESTIMATE LINES (NO PUBLIC PRICE)</font><br/><font size=12>{n_est}</font>", HDR)]],
                 colWidths=[2.7 * inch, 1.7 * inch, 2.3 * inch, 1.0 * inch, 2.3 * inch])
    head.setStyle(TableStyle([("LINEBELOW", (0, 0), (-1, 0), 1.5, ACCENT), ("BOTTOMPADDING", (0, 0), (-1, -1), 8)]))
    story += [head, Spacer(1, 8)]
    t = Table(rows, colWidths=[1.05, 1.5, 0.35, 0.85, 0.75, 0.72, 1.25, 3.53], repeatRows=1)
    t._argW = [w * inch for w in t._argW]
    t.setStyle(TableStyle(style))
    story.append(t)
    story.append(Paragraph("Exclusions", H2))
    for e in data["exclusions"]:
        story.append(Paragraph("- " + e, P))
    story.append(Paragraph("References", H2))
    for line in references(groups):
        story.append(Paragraph(line, SMALL))
    # write-up
    wpath = os.path.join(HERE, "writeup.md")
    if os.path.exists(wpath):
        story.append(PageBreak())
        for block in open(wpath).read().split("\n\n"):
            b = block.strip()
            if not b:
                continue
            fig = re.match(r"^!\[(.*?)\]\((.+?)\)$", b)
            if fig:
                img = Image(os.path.join(HERE, fig.group(2)))
                k = min(7.6 * inch / img.imageWidth, 1.95 * inch / img.imageHeight)
                img.drawWidth, img.drawHeight, img.hAlign = img.imageWidth * k, img.imageHeight * k, "LEFT"
                story.append(KeepTogether([img, Paragraph(fig.group(1), SMALL), Spacer(1, 8)]))
                continue
            b = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", b)
            b = re.sub(r"`(.+?)`", r"<font name='Courier'>\1</font>", b)
            if b.startswith("# "):
                story.append(Paragraph(b[2:], H1))
            elif b.startswith("## "):
                story.append(Paragraph(b[3:], H2))
            elif b.startswith("- "):
                for line in b.split("\n"):
                    story.append(Paragraph("&bull; " + line[2:], P))
            elif re.match(r"^\d+\. ", b):
                for line in b.split("\n"):
                    story.append(Paragraph(line, P))
            elif b.startswith("|"):
                lines = [l for l in b.split("\n") if not re.match(r"^\|\s*-", l)]
                cells = [[Paragraph(c.strip(), BODY) for c in l.strip("|").split("|")] for l in lines]
                first = 3.2 * inch if len(cells[0]) > 3 else None
                tt = Table(cells, hAlign="LEFT", colWidths=[first] + [None] * (len(cells[0]) - 1))
                tt.setStyle(TableStyle([("GRID", (0, 0), (-1, -1), 0.25, colors.HexColor("#bbbbbb")),
                                        ("TOPPADDING", (0, 0), (-1, -1), 1.5), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
                                        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#f1ede8"))]))
                story += [tt, Spacer(1, 6)]
            else:
                story.append(Paragraph(b.replace("\n", " "), P))
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
    return total, lo_t, hi_t


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="lean", choices=["full", "lean"])
    ap.add_argument("--out", default=os.path.join(HERE, "Hangar_Scan_BOM.pdf"))
    a = ap.parse_args()
    print(build(a.variant, a.out))
