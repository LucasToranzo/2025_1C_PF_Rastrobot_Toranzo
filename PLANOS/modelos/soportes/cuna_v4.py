"""
Cuna v4: CAMA PLANA + ganchos en L a presión (honguito), 2 abajo + 2 arriba + 1 tope delantero.
 - C2a cama: placa plana (se imprime acostada), topes traseros fijos, resortes, ventana,
   agujeros para los honguitos (abajo fijos, arriba ranura ±1,5 mm) y para las orejas (igual que v3).
 - C2d gancho (x5, todos iguales): pata en L con labio (chaflán 45°), honguito partido y llave antigiro.
   Se imprime de costado.
 - Orejas: las mismas de la v3 (C2b, C2c).
"""
import math
import cadquery as cq
import soporte_cam as S
import cuna_v3 as V3
from soporte_cam import lbox, yz_prism, TB, T0, T1, LIP_T, S_LOW, S0, S1, WALL, XA, XB

# ----------------------------------------------------------------- gancho (coordenadas de la cuna, centrado en x)
GW = 10.0                    # ancho del gancho
LEG_S0, LEG_S1 = -1.5, S0    # pata: de s=-1,5 al borde del teléfono (s=3)
LIP_S = 3.0                  # cuánto cubre el labio el dorso
CHF = 2.0
PIN_D, PIN_HOLE = 4.0, 4.3
HEAD_D = 4.9
PIN_X = -GW / 2 + HEAD_D / 2          # honguito tangente a la cara que va contra la cama al imprimir
PIN_S = (LEG_S0 + LEG_S1) / 2
SLIT = 1.2
KEY_X = (1.5, 4.5)
KEY_S = (-0.5, 2.0)
KEY_DEPTH = 2.0

CLIPS_BOT = (-64.0, 45.0)    # ganchos de abajo (donde la placa tiene borde suficiente)
CLIPS_TOP = (-58.0, 45.0)    # ganchos de arriba
FRONT_SC = 15.0              # tope delantero: centro en s (lejos del jack)
TOP_ADJ = 1.5                # ajuste de los ganchos de arriba (±)


def _st_prism(pts_st, x0, x1):
    return yz_prism([(-t, s) for s, t in pts_st], x0, x1)


def gancho_local():
    """gancho de ABAJO, centrado en x = 0"""
    x0, x1 = -GW / 2, GW / 2
    g = lbox(x0, x1, LEG_S0, LEG_S1, T0, T1 + LIP_T)                         # pata
    g = g.union(_st_prism([(LEG_S1 - 0.01, T1 - CHF), (LEG_S1 + CHF, T1), (LEG_S1 + LIP_S, T1),
                           (LEG_S1 + LIP_S, T1 + LIP_T), (LEG_S1 - 0.01, T1 + LIP_T)], x0, x1))   # labio
    # honguito (eje a lo largo de -t, entra en la placa de t=10 a t=7)
    def cyl(r, t_hi, t_lo):
        return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, t_hi - t_lo, cq.Vector(PIN_X, -t_hi, PIN_S), cq.Vector(0, 1, 0)))
    pin = cyl(PIN_D / 2, T0 + 0.01, TB - 0.2)
    pin = pin.union(cyl(HEAD_D / 2, TB - 0.2, TB - 0.8))
    pin = pin.union(cq.Workplane("XY").add(cq.Solid.makeCone(HEAD_D / 2, 1.6, 1.8, cq.Vector(PIN_X, -(TB - 0.8), PIN_S), cq.Vector(0, 1, 0))))
    pin = pin.cut(lbox(PIN_X - 5, PIN_X + 5, PIN_S - SLIT / 2, PIN_S + SLIT / 2, TB - 3, T0 - 1.0))    # ranura (las patitas abren en s)
    g = g.union(pin)
    # llave antigiro (trapecio: se imprime sin voladizo)
    key = (cq.Workplane("XY").polyline([(KEY_X[0], -T0 - 0.01), (KEY_X[1], -T0 - 0.01), (KEY_X[1], -(T0 - KEY_DEPTH)),
                                         (KEY_X[0] + KEY_DEPTH, -(T0 - KEY_DEPTH))]).close()
           .extrude(KEY_S[1] - KEY_S[0]).translate((0, 0, KEY_S[0])))
    g = g.union(key)
    g = g.cut(lbox(x0 - 10, x0, -20, 20, 0, 40))     # cara plana para la cama
    return g


def colocar(g, donde, xc=0.0):
    """donde: 'abajo' | 'arriba' | 'adelante'"""
    if donde == "abajo":
        return g.translate((xc, 0, 0))
    if donde == "arriba":
        return g.rotate((0, 0, 0), (0, 1, 0), 180).translate((xc, 0, S0 + S1))
    if donde == "adelante":
        # +s del gancho -> -x ; x del gancho -> +s
        return g.rotate((0, 0, 0), (0, 1, 0), -90).translate((XB + S0, 0, FRONT_SC))
    raise ValueError(donde)


def _hole_cut(plate, donde, xc, adj=0.0):
    """agujero del honguito + ranura de la llave, en la placa, para un gancho colocado"""
    pin = (cq.Workplane("XZ").slot2D(PIN_HOLE + 2 * adj, PIN_HOLE, angle=90) if adj > 0 else cq.Workplane("XZ").circle(PIN_HOLE / 2))
    pin = pin.extrude(-6).translate((PIN_X, -(T0 + 1), PIN_S))          # de t=11 a t=5 (atraviesa la placa)
    key = lbox(KEY_X[0] - 0.2, KEY_X[1] + 0.2, KEY_S[0] - 0.2 - adj, KEY_S[1] + 0.2 + adj, TB - 1, T0 + 1)
    cutter = pin.union(key)
    return plate.cut(colocar(cutter, donde, xc))


def cama_local():
    x0, x1 = XA - WALL, XB + WALL
    p = lbox(x0, x1, S_LOW, S1 + WALL, TB, T0)
    for xc in CLIPS_TOP:                                                # orejitas para los ganchos de arriba
        p = p.union(lbox(xc - GW / 2 - 2, xc + GW / 2 + 2, S1, S1 + 7.5, TB, T0))
    p = p.union(lbox(XB, XB + 6.5, FRONT_SC - GW / 2 - 2, FRONT_SC + GW / 2 + 2, TB, T0))   # orejita del tope delantero
    # topes traseros fijos (dejan libre el USB-C)
    for s0, s1 in ((8.0, 26.0), (52.0, 70.0)):
        p = p.union(lbox(XA - WALL, XA, s0, s1, TB, T0 + 6.0))
    # ventana
    p = p.cut(lbox(-28.0, 12.0, 14.0, 62.0, TB - 1, T0 + 1))
    # resortes (igual que v3)
    sm = S0 + S.PH_W / 2
    for fx0, fx1 in V3.TABS:
        p = p.cut(lbox(fx0, fx1 + 1.0, sm - 7.0, sm - 6.0, TB - 1, T0 + 1))
        p = p.cut(lbox(fx0, fx1 + 1.0, sm + 6.0, sm + 7.0, TB - 1, T0 + 1))
        p = p.cut(lbox(fx1, fx1 + 1.0, sm - 7.0, sm + 7.0, TB - 1, T0 + 1))
        p = p.cut(lbox(fx0, fx1 + 1.0, sm - 6.01, sm + 6.01, TB + V3.TAB_T, T0 + 1))
        bump = (cq.Workplane("XY").circle(2.8).extrude(10.0).translate((fx1 - 3.2, -(T0 + 1.6 - 2.8), sm - 5.0))
                .intersect(lbox(fx1 - 6.5, fx1, sm - 5.0, sm + 5.0, TB + V3.TAB_T - 0.01, T0 + 1.6)))
        p = p.union(bump)
    # agujeros de los ganchos
    for xc in CLIPS_BOT:
        p = _hole_cut(p, "abajo", xc)
    for xc in CLIPS_TOP:
        p = _hole_cut(p, "arriba", xc, TOP_ADJ)
    p = _hole_cut(p, "adelante", 0.0)
    # tornillos de las orejas (igual que v3)
    for xs in V3.FOOT_SCREW_X:
        for ss in V3.FOOT_SCREW_S:
            p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.7, 6.0, cq.Vector(xs, -(T0 + 0.5), ss), cq.Vector(0, 1, 0))))
            p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCone(3.3, 1.7, 1.6, cq.Vector(xs, -(T0 + 0.01), ss), cq.Vector(0, 1, 0))))
    return p


def ganchos_montados():
    g = gancho_local()
    out = []
    for xc in CLIPS_BOT:
        out.append(colocar(g, "abajo", xc))
    for xc in CLIPS_TOP:
        out.append(colocar(g, "arriba", xc))
    out.append(colocar(g, "adelante"))
    return out
