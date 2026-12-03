"""
Soporte en H para motores - Rastrojero (cara inferior del piso 0)  v2
Ajustado al modelo real P0_piso0_potencia.stl (170.4 x 173.4 mm, trompa R~44.7).

Orientacion de IMPRESION:
  z = 0 -> cara lisa (va contra la cara inferior del piso 0)
  +z    -> hacia el suelo cuando esta montado
  X     -> largo del robot (+X = frente / trompa)
  Y     -> ancho (eje de las ruedas)

Cada "barra" de la H son dos nervios (a los lados del motor) + las dos placas.
Sobre el motor no hay material: el motor queda a 1 mm del piso 0 (robot mas bajo).
Fijacion: autoperforantes desde arriba del piso 0 hacia los nervios
(usar los agujeros de la H como plantilla para agujerear el piso).
"""
import math
import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import Polygon

import os
PISO_STL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "carroceria", "P0_piso0_potencia.stl")

# ---------------- PARAMETROS ----------------
MOTOR_CARA = 39.5   # cara de montaje del motor
PASO_AGUJ  = 30.0   # agujeros motor entre centros
AGUJ_D     = 3.3
EJE_D      = 12.0
LUZ_MOTOR  = 1.0    # luz motor-nervio y motor-piso
NERV_W     = 5.5    # espesor de nervios
NERV_H     = 14.0   # alto de nervios
PLACA_T    = 5.0
RETIRO     = 0.3    # retiro respecto del borde del piso
CART_L     = 18.0   # cartela nervio-placa
LINK_W     = 30.0
LINK_H     = 10.0
PILOTO_D   = 2.8    # autoperforante ~3.5 mm
PILOTO_PROF = 12.0
ALIVIO_OFF = 0.8    # alivio alrededor de cada agujero del piso
ALIVIO_PROF = 4.0
MUESCA_A, MUESCA_P = 2.0, 1.0
# --------------------------------------------

# contorno real del piso 0
m = trimesh.load(PISO_STL)
loops = [np.array(e)[:, :2] for e in m.section(plane_origin=[0, 0, 0.3],
                                               plane_normal=[0, 0, 1]).discrete]
loops.sort(key=lambda l: -Polygon(l).area)
contorno = Polygon(loops[0]).buffer(-RETIRO).simplify(0.05)
agujeros_piso = [Polygon(l) for l in loops[1:]]
XMAX = contorno.bounds[2]
YMAX = contorno.bounds[3]

HALF = MOTOR_CARA / 2 + LUZ_MOTOR + NERV_W          # semiancho de cada barra (en X)
A = XMAX - HALF                                      # posicion de ejes: +-A
EJE_Z = MOTOR_CARA / 2 + LUZ_MOTOR                   # eje del motor bajo el piso
PLACA_H = EJE_Z + MOTOR_CARA / 2 + 0.5
YP_IN = YMAX - PLACA_T                               # cara interna de placas


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(
        ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def prisma(poly, z0, z1):
    pts = list(poly.exterior.coords)[:-1]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


part = None
def add(s):
    global part
    part = s if part is None else part.union(s)

nervios_x = []
for sa in (-1, 1):
    a = sa * A
    xs = [(a - HALF, a - HALF + NERV_W), (a + HALF - NERV_W, a + HALF)]
    for (x0, x1) in xs:
        nervios_x.append((x0 + x1) / 2)
        add(box(x0, x1, -YMAX, YMAX, 0, NERV_H))
        # cartelas nervio -> placa
        xc = (x0 + x1) / 2
        for sy in (-1, 1):
            yi = sy * YP_IN
            tri = (cq.Workplane("YZ")
                   .polyline([(yi, NERV_H), (yi - sy * CART_L, NERV_H), (yi, NERV_H + CART_L)])
                   .close().extrude(NERV_W / 2, both=True).translate((xc, 0, 0)))
            add(tri)
    for sy in (-1, 1):
        y0, y1 = sorted((sy * YP_IN, sy * YMAX))
        add(box(a - HALF, a + HALF, y0, y1, 0, PLACA_H))

# barra central (une nervios internos)
xi = A - HALF + NERV_W
add(box(-xi - 0.01, xi + 0.01, -LINK_W / 2, LINK_W / 2, 0, LINK_H))

# recorte al contorno (atras/costados); adelante se deja asomar la barra frontal
recorte = prisma(contorno, -1, PLACA_H + 1).union(
    box(A - HALF - 1, A + HALF, -YMAX, YMAX, -1, PLACA_H + 1))
part = part.intersect(recorte)

# agujeros en placas
def teardrop_y(r, length):
    s = r / math.sqrt(2)
    c = cq.Workplane("XZ").circle(r).extrude(length / 2, both=True)
    t = (cq.Workplane("XZ").polyline([(-s, s), (0, r * math.sqrt(2)), (s, s), (0, 0)])
         .close().extrude(length / 2, both=True))
    return c.union(t)

for sa in (-1, 1):
    for sy in (-1, 1):
        a, yc = sa * A, sy * (YMAX - PLACA_T / 2)
        part = part.cut(teardrop_y(EJE_D / 2, PLACA_T + 2).translate((a, yc, EJE_Z)))
        for dx in (-1, 1):
            for dz in (-1, 1):
                part = part.cut(cq.Workplane("XZ").circle(AGUJ_D / 2)
                                .extrude(PLACA_T / 2 + 1, both=True)
                                .translate((a + dx * PASO_AGUJ / 2, yc, EJE_Z + dz * PASO_AGUJ / 2)))

# alivios donde el piso tiene agujeros/ranuras (puntas de autoperforantes, cables)
for h in agujeros_piso:
    part = part.cut(prisma(h.buffer(ALIVIO_OFF).simplify(0.05), -0.5, ALIVIO_PROF))

# pilotos para autoperforantes
pilotos = [(x, y) for x in nervios_x for y in (-75.0, 0.0, 75.0)]
pilotos += [(-15.0, 0.0), (15.0, 0.0)]
for (x, y) in pilotos:
    part = part.cut(cq.Workplane("XY").circle(PILOTO_D / 2).extrude(PILOTO_PROF + 0.5)
                    .translate((x, y, -0.5)))

# muescas de alineacion: eje de rueda en cara externa de placas, y centro adelante/atras
for sa in (-1, 1):
    for sy in (-1, 1):
        yo, a = sy * YMAX, sa * A
        v = (cq.Workplane("XY").polyline([(a - MUESCA_A / 2, yo), (a, yo - sy * MUESCA_P),
                                          (a + MUESCA_A / 2, yo)]).close()
             .extrude(PLACA_H + 1).translate((0, 0, -0.5)))
        part = part.cut(v)
    xo = sa * (A + HALF)
    v = (cq.Workplane("XY").polyline([(xo, -MUESCA_A / 2), (xo - sa * MUESCA_P, 0),
                                      (xo, MUESCA_A / 2)]).close()
         .extrude(NERV_H + 1).translate((0, 0, -0.5)))
    part = part.cut(v)

if __name__ == "__main__":
    cq.exporters.export(part, "soporte_H_motores_v2.stl", tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(part, "soporte_H_motores_v2.step")
    bb = part.val().BoundingBox()
    print(f"Caja H: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}")
    print(f"Ejes en x = +-{A:.1f}  -> distancia entre ejes {2*A:.1f}")
    print(f"Eje motor {EJE_Z:.2f} bajo el piso; placa {PLACA_H:.2f}")
    print(f"Cara inferior del piso a {30+EJE_Z:.2f} mm del suelo (rueda D60)")
    print("valido", part.val().isValid(), "solidos", len(part.solids().vals()))
