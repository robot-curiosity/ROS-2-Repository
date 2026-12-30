#!/usr/bin/env python3
"""Draws docs/tag_sheet.pdf (US Letter). Only needed to change the sheet; needs OpenCV and reportlab, not the Pi.

  python3 vision/make_tag_sheet.py docs/tag_sheet.pdf
"""
import sys
from pathlib import Path

import cv2
from reportlab.lib.units import cm
from reportlab.pdfgen import canvas

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from aim_session import SPOTS  # noqa: E402
from so101_pickup.tag_sheet import PAN_AXIS_X, TAG_M, TAGS  # noqa: E402

W, H = 21.59, 27.94
UNDER_BASE = 4.2                    # cm of paper under the arm
FRONT = 6.46 - PAN_AXIS_X * 100     # front of the base, cm forward of the pan axis
# Left half of the bottom plate, mm in the arm base frame: base_so101_v2.stl (TheRobotStudio SO-ARM100, Apache 2.0) cut 3.4 mm up.
BASE = [(19.4, 9.2), (21.6, 10.5), (41.9, 10.5), (63.4, 22.8), (64.6, 24.5), (64.6, 31.1), (64.1, 32.2), (62.7, 33.2),
        (24.7, 55.1), (23.8, 55.4), (15.0, 55.4)]


def xy(fwd, left):
    return (W / 2 - left) * cm, (fwd - FRONT + UNDER_BASE) * cm


def draw(path):
    c = canvas.Canvas(str(path), pagesize=(W * cm, H * cm), invariant=1)
    c.setTitle("Curiosity tag sheet")
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    cell = TAG_M * 100 / 8
    for i, (f, left) in TAGS.items():
        bits = cv2.aruco.generateImageMarker(d, i, 8)
        for r in range(8):
            n = 0
            while n < 8:                                    # one box per run of black cells, so no hairlines between them
                m = n
                while m < 8 and bits[r, m] == 0:
                    m += 1
                if m > n:
                    x, y = xy(f + TAG_M * 50 - (r + 1) * cell, left + TAG_M * 50 - n * cell)
                    c.rect(x, y - (0.3 if r < 7 else 0), (m - n) * cell * cm, cell * cm + (0.3 if r < 7 else 0), stroke=0, fill=1)
                n = max(m, n + 1)

    c.setLineWidth(0.8)
    for i, (f, left) in enumerate(SPOTS):
        x, y = xy(f, left)
        c.circle(x, y, 0.35 * cm)
        c.line(x - 0.55 * cm, y, x + 0.55 * cm, y)
        c.line(x, y - 0.55 * cm, x, y + 0.55 * cm)
        c.setFont("Helvetica-Bold", 13)
        c.drawCentredString(x + (-1.3 if left < 0 else 1.3) * cm, y - 0.16 * cm, str(i + 1))

    for side in (1, -1):                                    # the arm stands here
        p = c.beginPath()
        for n, (x_mm, y_mm) in enumerate(BASE):
            q = xy(x_mm / 10 - PAN_AXIS_X * 100, side * y_mm / 10)
            (p.lineTo if n else p.moveTo)(*q)
        c.setLineWidth(1.2)
        c.drawPath(p, stroke=1, fill=0)
    c.setDash(4, 3)
    c.setLineWidth(0.6)
    c.line(*xy(FRONT - UNDER_BASE, 0), *xy(2.8, 0))
    c.setDash()
    c.setFont("Helvetica-Bold", 11)
    c.drawCentredString(*xy(3.1, 0), "PUT THE ARM BASE ON THIS OUTLINE")

    x, y = xy(6.3, 5)
    c.setLineWidth(1)
    c.line(x, y, x + 10 * cm, y)
    for k in range(11):
        c.line(x + k * cm, y, x + k * cm, y + (0.5 if k % 5 == 0 else 0.3) * cm)
    c.setFont("Helvetica", 9)
    c.drawCentredString(x + 5 * cm, y - 0.45 * cm, "This line must measure exactly 10 cm. If not, print again at 100 percent (US Letter).")
    c.drawCentredString(x + 5 * cm, y - 0.95 * cm, "Both front feet of the base on the outline, paper flat, taped down. Then do not move the arm or the paper.")
    c.save()


if __name__ == "__main__":
    draw(sys.argv[1])
