"""Eslabones del brazo Rastrojero/Robotito — reconstruidos de los originales (Onshape) y alargados.
Ejes del eslabón: X = largo (eje de la articulación de origen en x=0), Y = espesor (±10), Z = alto (±20).
Cara Y+ = lado del servo que lo mueve (buje estriado). Cara Y- = cara exterior (texto grande, tornillo M3)."""
import math
import cadquery as cq
from cadquery import exporters

# ------------------------------------------------ PARÁMETROS
T, H, R = 20.0, 40.0, 20.0      # espesor, alto, radio de los extremos
FIL = 1.0                       # redondeo de aristas
D1 = 30.0                       # alargue eslabón 1 (hombro → codo):  92 → 122 mm
D2 = 50.0                       # alargue eslabón 2 (codo → punta):  61,8 → 111,8 mm
E1_AXES = 92.0 + D1
E2_LEN = 61.8 + D2

# buje estriado directo al eje del servo (MG946R: 25 dientes, ~5,9 mm) + tornillo M3 central
SPL_N, SPL_OD, SPL_ID, SPL_DEPTH = 25, 5.95, 5.35, 4.0
BOSS_D, BOSS_H = 13.0, 2.0      # resalte que separa el eslabón de la carcasa del servo
SCREW_D, CB_D, FLOOR = 3.3, 6.6, 3.0

# servo del codo dentro del eslabón 1 (medidas tomadas del original)
WIN = (40.2, 20.2)              # ventana pasante
WIN_X = (-30.2, 10.0)           # respecto del eje del codo
TAB = (54.6, 20.2, 2.0)         # rebaje de las solapas (cara Y+)
TAB_X = (-37.4, 17.2)
TAB_HOLES = [(-34.2, 5.0), (-34.2, -5.0), (14.0, 5.0), (14.0, -5.0)]

# canal interno para cables (entra el conector de servo 8 × 3 mm)
CH_Z, CH_H, CH_W = 15.0, 6.0, 8.0
HOLE = (10.0, 6.5)              # bocas en la cara superior (Z+)

ENG = 0.6                       # profundidad de grabado
F_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
F_COND = "/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf"

# ------------------------------------------------ HELPERS
def box(lx, ly, lz, x=0, y=0, z=0):
    return cq.Workplane("XY").box(lx, ly, lz).translate((x, y, z))

def stadium(x0, x1):
    """placa con extremos redondos centrados en x0 y x1"""
    s = (cq.Workplane("XZ").center((x0 + x1) / 2, 0).slot2D(x1 - x0 + 2 * R, 2 * R).extrude(T / 2, both=True))
    return s.edges().fillet(FIL)

def spline_profile():
    pts = []
    for i in range(SPL_N):
        a0 = 2 * math.pi * i / SPL_N
        da = 2 * math.pi / SPL_N
        for f, r in ((0.0, SPL_ID / 2), (0.15, SPL_OD / 2), (0.5, SPL_OD / 2), (0.65, SPL_ID / 2)):
            a = a0 + f * da
            pts.append((r * math.cos(a), r * math.sin(a)))
    return pts

def hub(part, x):
    """resalte + estriado en cara Y+, tornillo M3 con alojamiento de cabeza desde Y-"""
    boss = cq.Workplane("XZ").circle(BOSS_D / 2).extrude(-BOSS_H).translate((x, T / 2, 0))   # hacia +Y
    part = part.union(boss.edges(">Y").fillet(0.6))
    top = T / 2 + BOSS_H
    spl = cq.Workplane("XZ").polyline(spline_profile()).close().extrude(SPL_DEPTH).translate((x, top, 0))  # hacia -Y
    part = part.cut(spl)
    part = part.cut(cq.Workplane("XZ").circle(SCREW_D / 2).extrude(-(T + BOSS_H + 2)).translate((x, -T / 2 - 1, 0)))
    cb_depth = (T + BOSS_H) - SPL_DEPTH - FLOOR
    part = part.cut(cq.Workplane("XZ").circle(CB_D / 2).extrude(-cb_depth).translate((x, -T / 2 - 0.01, 0)))
    return part

def text_on(face, txt, size, x, z_or_y, font, depth=ENG, halign="center"):
    """grabado: face = 'Y-' (cara exterior) o 'Z+' (canto superior)"""
    if face == "Y-":
        t = (cq.Workplane("XZ").text(txt, size, -(depth + 0.3), fontPath=font, halign=halign, valign="center", combine=False)
             .mirror("YZ") if False else
             cq.Workplane("XZ").text(txt, size, depth + 0.3, fontPath=font, halign=halign, valign="center", combine=False))
        # en XZ el texto se lee desde -Y: correcto para la cara exterior
        return t.translate((x, -T / 2 + depth, z_or_y))
    else:  # 'Z+': se lee desde arriba
        t = cq.Workplane("XY").text(txt, size, depth + 0.3, fontPath=font, halign=halign, valign="center", combine=False)
        return t.translate((x, z_or_y, H / 2 - depth))

def channel(part, x0, x1, servo_slot=None):
    part = part.cut(box(x1 - x0, CH_W, CH_H, (x0 + x1) / 2, 0, CH_Z).edges("|X").fillet(1.5))
    for xc in (x0 + HOLE[0] / 2 + 1, x1 - HOLE[0] / 2 - 1):          # bocas de entrada/salida (cara Z+)
        part = part.cut(cq.Workplane("XY").slot2D(HOLE[0], HOLE[1]).extrude(10).translate((xc, 0, CH_Z)))
    if servo_slot:                                                    # paso del cable del servo del codo
        a, b = servo_slot
        z0 = WIN[1] / 2 - 0.5
        part = part.cut(box(b - a, CH_W, CH_Z - z0, (a + b) / 2, 0, (z0 + CH_Z) / 2))
    return part

import json, os
LOGO_POLYS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "logo", "fiunlz_polys.json")))["polys"]

def logo_fiunlz(x, z, d, depth=ENG):
    """logo FIUNLZ grabado en la cara exterior (Y-): anillo + 12 triángulos. Visto desde -Y."""
    r = d / 2
    cut = (cq.Workplane("XZ").circle(r).circle(r - 0.9).extrude(depth + 0.3))
    for poly in LOGO_POLYS:
        pts = [(px * r, pz * r) for px, pz in poly]
        cut = cut.union(cq.Workplane("XZ").polyline(pts).close().extrude(depth + 0.3))
    return cut.translate((x, -T / 2 + depth, z))

# ------------------------------------------------ ESLABÓN 1 (hombro → codo)
def eslabon1():
    xe = E1_AXES                                      # eje del codo
    p = stadium(0.0, xe + 8.0)
    p = hub(p, 0.0)
    # servo del codo
    p = p.cut(box(WIN[0], T + 2, WIN[1], xe + (WIN_X[0] + WIN_X[1]) / 2, 0, 0))
    p = p.cut(box(TAB_X[1] - TAB_X[0], TAB[2] + 0.01, TAB[1], xe + (TAB_X[0] + TAB_X[1]) / 2, T / 2 - TAB[2] / 2 + 0.005, 0))
    for hx, hz in TAB_HOLES:
        p = p.cut(cq.Workplane("XZ").circle(0.75).extrude(T / 2 + 1, both=True).translate((xe + hx, 0, hz)))
    # canal de cables: del extremo del codo (entra el cable de la pinza + el del servo del codo) hasta el hombro
    p = channel(p, 12.0, xe + 6.0, servo_slot=(xe + WIN_X[0] + 2, xe + WIN_X[0] + 12))
    # textos
    p = p.cut(logo_fiunlz(20.5, 0.0, 28.0))
    p = p.cut(text_on("Y-", "FIUNLZ", 7.0, 57.0, 7.0, F_BOLD))
    p = p.cut(text_on("Y-", "Robotito", 8.0, 57.0, -5.5, F_BOLD))
    p = p.cut(text_on("Z+", "Universidad Argentina", 4.2, 62.0, 4.2, F_COND))
    p = p.cut(text_on("Z+", "Pública. Gratuita. De Calidad", 4.2, 62.0, -4.2, F_COND))
    return p

# ------------------------------------------------ ESLABÓN 2 (codo → pinza)
def eslabon2():
    xend = E2_LEN
    p = stadium(0.0, xend)
    p = p.cut(box(R + 2, T + 2, H + 2, xend + (R + 2) / 2, 0, 0))     # extremo recto (va la pinza)
    p = hub(p, 0.0)
    p = channel(p, 12.0, xend - 4.0)
    # UNLZ distribuido en el largo nuevo
    letters, x0, x1 = "UNLZ", 17.0, xend - 8.0
    step = (x1 - x0) / len(letters)
    for i, ch in enumerate(letters):
        p = p.cut(text_on("Y-", ch, 24.0, x0 + step * (i + 0.5), 0.0, F_BOLD, depth=0.8))
    p = p.cut(text_on("Z+", "Robotito", 6.5, (20 + xend - 14) / 2, 0.0, F_BOLD))
    return p

if __name__ == "__main__":
    for n, f in (("Eslabon_1", eslabon1), ("Eslabon_2", eslabon2)):
        s = f(); v = s.val(); b = v.BoundingBox()
        print(n, v.isValid(), len(v.Solids()), "ext", round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1), "vol", round(v.Volume() / 1000, 1))
