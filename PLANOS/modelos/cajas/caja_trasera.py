"""
Rastrojero Bot — E1_caja_trasera (v6): batea que se acopla atrás de la caja y recibe los objetos que suelta el brazo.
Usa las cotas de rastrojero_chasis.py (mismos ejes: X+ adelante, Y+ izquierda, Z+ arriba).

Montaje (reemplaza a la puerta trasera D2):
  1. Sacar el perno de la bisagra trasera y la puerta D2.
  2. Apoyar la batea: la pared delantera contra la trasera del carro (P1 + P2) y la pestaña sobre la
     bisagra fija, con los separadores sobre los 3 anclajes de expansión.
  3. 3 tornillos M3x14 desde arriba (tuerca cautiva bajo la caja, en el P2).
  4. Las trabas de las puertas laterales (perno de filamento ~12 mm) entran en los parantes de la batea.
"""
import cadquery as cq
from rastrojero_chasis import (L, W, RR, KR, AXZ, DH, ZT2, GY, REAR_F, LATCH_RX, LATCH_Z,
                               PIN_FIX, CLEAR, EXP_HOLES, LOGO_DOOR, WSQ,
                               box, cyl, ycyl, off, prism, badge_at)

# ---------------------------------------------------------------- PARÁMETROS
LEN = 119.6                # 12 cm desde la cara trasera del carro (XB0 ya está 0.4 detrás)
XR = -L / 2                # -87  cara trasera del carro
XB0 = XR - 0.4             # -87.4 frente de los laterales (0.4 de luz con las puertas laterales)
XB1 = XB0 - LEN            # -152.4 cara trasera
TW = 2.5                   # paredes
ZB0 = 47.0                 # fondo de la batea = inicio del piso 1 (la llave queda libre abajo)
FL = 3.0                   # espesor del piso
ZRIM = AXZ + DH            # 124.5 = alto de las puertas
CONTACT = XR - 0.2         # pared delantera apoyada contra la trasera del carro (P1 + P2)
FW = 3.2
ZBR0 = AXZ + KR + 0.5      # 102  pestaña por encima de la bisagra fija
ZBR1 = ZBR0 + 3.0          # 105
XBR1 = -74.0               # fin de la pestaña sobre la caja
BOSS_R = 3.8
POST_Y0 = GY - 10.0        # parantes con la traba de las puertas laterales


MARCA_W = 130.0            # ancho de "Rastrobot" (con la cola)
MARCA_Z = 88.0             # línea de base de "Rastrobot"
SUB_ESC = 0.65             # "Robotito" más chico
SUB_Z = 61.0               # línea de base de "Robotito"
MARCA_REL = 1.2            # relieve


def _relieve(geom, esc, zbase):
    """Polígonos shapely (u = derecha del que mira desde atrás, v = arriba) -> sólidos en la cara trasera."""
    from shapely.geometry import Polygon, MultiPolygon
    polys = [geom] if isinstance(geom, Polygon) else list(geom.geoms)
    minx, _, maxx, _ = geom.bounds
    cx = (minx + maxx) / 2
    X0 = XB1 + 0.3
    to3 = lambda u, v: cq.Vector(X0, -(u - cx) * esc, zbase + v * esc)
    sol = None
    for pg in polys:
        outer = cq.Wire.makePolygon([to3(*c) for c in pg.exterior.coords[:-1]], close=True)
        inner = [cq.Wire.makePolygon([to3(*c) for c in h.coords[:-1]], close=True) for h in pg.interiors]
        s = cq.Solid.extrudeLinear(cq.Face.makeFromWires(outer, inner), cq.Vector(-(MARCA_REL + 0.3), 0, 0))
        sol = s if sol is None else sol.fuse(s)
    return cq.Workplane("XY").add(sol.clean())


def marca_trasera():
    """Emblema estilo 'Rastrojero Diesel' en la cara trasera: Rastrobot y abajo, más chico, Robotito."""
    from letras_rastrojero import palabra
    g1 = palabra("Rastrobot")
    esc = MARCA_W / (g1.bounds[2] - g1.bounds[0])
    g2 = palabra("Robotito", t=0.11)          # horizontales un poco más gruesas: es más chica
    return _relieve(g1, esc, MARCA_Z).union(_relieve(g2, esc * SUB_ESC, SUB_Z))


def caja_trasera():
    # ---- cascarón: piso + laterales + fondo, esquinas traseras R8 como el carro
    shell = box(XB0 - XB1, W, ZRIM - ZB0, (XB0 + XB1) / 2, 0, ZB0).edges("|Z and <X").fillet(RR)
    p = shell.cut(box(XB0 - XB1, W - 2 * TW, ZRIM, (XB0 + XB1) / 2 + TW + 1, 0, ZB0 + FL))

    # ---- pared delantera apoyada contra el carro + pestaña sobre los anclajes
    p = p.union(box(FW, W, ZBR1 - ZB0, CONTACT - FW / 2, 0, ZB0))
    p = p.union(box(XBR1 - (CONTACT - FW), 2 * GY, ZBR1 - ZBR0, (XBR1 + CONTACT - FW) / 2, 0, ZBR0))
    for x, y in EXP_HOLES:                  # separadores hasta la caja + M3 (tuerca cautiva en el P2)
        p = p.union(cyl(BOSS_R, ZBR0 - ZT2 + 0.01, x, y, ZT2))
        p = p.cut(cyl(CLEAR / 2, ZBR1 - ZT2 + 2, x, y, ZT2 - 1))
        p = p.cut(cyl(3.1, 2.0, x, y, ZBR1 - 2.0))

    # ---- parantes laterales (pilar + poste sobre la pestaña) con la traba de las puertas
    for sy in (1, -1):
        p = p.union(box(XB0 + 0.1 - (CONTACT - FW), W / 2 - POST_Y0, ZRIM - ZB0,
                        (XB0 + 0.1 + CONTACT - FW) / 2, sy * (POST_Y0 + W / 2) / 2, ZB0))
        p = p.union(box(4.6, GY - POST_Y0, ZRIM - ZBR1 + 0.01, XR + 2.0 - 0.3, sy * (POST_Y0 + GY) / 2, ZBR1 - 0.01)
                    .edges(">Z and |Y").fillet(1.0))
        p = p.cut(ycyl(PIN_FIX / 2, sy * (GY + 1), sy * (GY - 9.5), LATCH_RX, LATCH_Z))

    # ---- estética: tablones + logo IME en los laterales, tablones atrás
    zs = (AXZ + 9.5, AXZ + 15.5, AXZ + 21.5)
    xc = (XB0 + XB1) / 2
    for sy in (1, -1):
        for z in zs:
            for a, b in ((XB1 + 6, xc - 11), (xc + 11, XB0 - 3)):
                p = p.cut(box(b - a, 1.2, 0.9, (a + b) / 2, sy * W / 2, z))
        p = p.union(badge_at(LOGO_DOOR, (xc, sy * W / 2, AXZ + 14.8), right=(-sy, 0, 0), normal=(0, sy, 0)))
    p = p.union(marca_trasera())

    # ---- lo que no puede tocar: el carro hasta la caja, la bisagra fija y el giro de las puertas laterales
    keep = prism(off(WSQ, 0.2), 0, ZT2)
    for a, b in REAR_F:
        keep = keep.union(ycyl(KR + 0.4, a - 0.4, b + 0.4, -L / 2 + 2.0, AXZ))
        keep = keep.union(box(3.2, b - a + 0.8, AXZ - ZT2 + 0.02, -L / 2 + 2.0, (a + b) / 2, ZT2 - 0.01))
    for sy in (1, -1):
        keep = keep.union(box(10, 10, 60, XR + 5 - 0.4, sy * (GY + 0.2 + 5), ZT2 - 5))
    return p.cut(keep)


if __name__ == "__main__":
    import sys
    out = sys.argv[1]
    s = caja_trasera()
    v = s.val()
    bb = v.BoundingBox()
    print("E1_caja_trasera", round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1),
          "vol", round(v.Volume() / 1000, 1), "cm3", "valid", v.isValid(), "solids", len(s.solids().vals()))
    cq.exporters.export(s, f"{out}/E1_caja_trasera.stl", tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(s, f"{out}/E1_caja_trasera.step")
