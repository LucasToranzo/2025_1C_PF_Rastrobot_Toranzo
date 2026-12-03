"""
Base v5 (soporte vertical): misma fijación que la C1 (2 tornillos de la caja + pestaña por el costado),
sin orejas ni pivote. La cama v4 se atornilla FIJA a una cuña sobre la pestaña con sus 4 agujeros avellanados
(los mismos donde iban las orejas), inclinada PHI grados (arriba hacia afuera).
El punto más alto de la cama queda a la altura del techo de la cabina (z = 151).
"""
import math
import cadquery as cq
import soporte_cam as S
import cuna_v3 as V3
from soporte_cam import box, yz_prism, ZT2, YE, BY_OUT, BY_IN, BT, SCREWS, POST, CLEAR, TB

PHI = 12.0
Z_TECHO = ZT2 + 56.0                  # techo de la cabina (151)
S_TOP, S_PAD_REF, PAD_MIN = 82.5, 12.0, 3.8
f = math.radians(PHI)
PZ5 = Z_TECHO - (S_TOP * math.cos(f) - TB * math.sin(f))          # el punto más alto de la cama toca la línea del techo
PU5 = (-BY_OUT + PAD_MIN) - (S_PAD_REF * math.sin(f) + TB * math.cos(f))
FL_Z0 = 79.5                          # pestaña hasta acá (no tapa la ventana USB del piso 1)
BX0, BX1 = -80.4, 24.0
PAD_X = (-71.0, -40.0)


def a_carro(sol):
    return sol.rotate((0, 0, 0), (1, 0, 0), PHI).translate((0, -PU5, PZ5))


def cara_cama(s):
    """punto (y, z) de la cara interna de la placa de la cama (t = TB) en coordenadas del carro"""
    u = PU5 + s * math.sin(f) + TB * math.cos(f)
    z = PZ5 + s * math.cos(f) - TB * math.sin(f)
    return (-u, z)


def base_v5():
    b = box(BX0, BX1, BY_OUT, BY_IN, ZT2, ZT2 + BT)
    b = b.union(box(BX0, BX1, BY_OUT, YE - 0.2, FL_Z0, ZT2 + BT))
    # cuña: entre la cara de la pestaña y la cara interna de la cama
    sA = (FL_Z0 - PZ5 + TB * math.sin(f)) / math.cos(f)
    sB = (ZT2 + BT - PZ5 + TB * math.sin(f)) / math.cos(f)
    (yA, zA), (yB, zB) = cara_cama(sA), cara_cama(sB)
    b = b.union(yz_prism([(BY_OUT + 0.01, FL_Z0), (yA, zA), (yB, zB), (BY_OUT + 0.01, ZT2 + BT)], *PAD_X))
    # agujeros guía M3 (perpendiculares a la placa de la cama) en los 4 agujeros de la cama
    nrm = cq.Vector(0, math.cos(f), math.sin(f))       # hacia adentro del carro (= -t)
    for xs in V3.FOOT_SCREW_X:
        for ss in V3.FOOT_SCREW_S:
            y, z = cara_cama(ss)
            b = b.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.25, 12.0, cq.Vector(xs, y - nrm.y * 0.5, z - nrm.z * 0.5), nrm)))
    # tornillos a la caja (igual que la C1)
    for x, y in SCREWS:
        b = b.cut(cq.Workplane("XY").slot2D(3.0 + CLEAR, CLEAR).extrude(BT + 2).translate((x, y, ZT2 - 1)))
        b = b.cut(cq.Workplane("XY").slot2D(3.0 + 6.5, 6.5).extrude(BT).translate((x, y, ZT2 + 1.6)))
    x0, x1, y0, y1 = POST
    b = b.cut(box(x0 - 1.0, x1 + 1.2, y0 - 0.6, BY_IN + 1, ZT2 - 1, ZT2 + BT + 1))
    b = b.cut(box(BX0 - 1, -80.4 + 0.0, -83.6, -50.0, ZT2 - 1, 102.6))     # bisagra de la puerta trasera
    return b
