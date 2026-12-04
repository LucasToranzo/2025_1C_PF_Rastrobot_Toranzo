"""
Cuna v3: se imprime ACOSTADA (placa trasera contra la cama).
 - C2a cuerpo: placa trasera + zócalo + pared superior + labios (chaflán 45°, sin voladizos) + tope trasero,
   resortes y gancho afinados desde ARRIBA (la cara de la cama queda plana).
 - C2b / C2c orejas: piezas separadas (pivote + ranura + escala), con un pie que se atornilla
   a la cara interna de la placa (2 tornillos M3 autorroscantes avellanados por oreja; opcional soldar con cautín).
Mismos ejes, misma ranura y mismas posiciones que la v2: sirven la base, los pasadores, tornillos y tuercas impresos.
"""
import math
import cadquery as cq
import soporte_cam as S
from soporte_cam import lbox, yz_prism, hull_pts, x_cyl, slot_pts, TB, BP, T0, T1, LIP_T, S_LOW, S0, S1, WALL, XA, XB, RIBS

CH = 2.0                 # chaflán de los labios (45°)
LIP_REACH = 3.0          # cuánto cubren los labios el dorso del teléfono
TAB_T = 1.8              # espesor de resortes y dedo del gancho
FOOT_T0, FOOT_T1 = 2.0, TB          # pie de la oreja: de t=2 a t=7 (5 mm), apoyado en la cara interna de la placa
FOOT_S = (8.0, 28.0)
FEET_X = [(RIBS[0][0], RIBS[0][0] + 14.0), (RIBS[1][1] - 16.0, RIBS[1][1])]   # trasera hacia +x, delantera hacia -x
FOOT_SCREW_X = [RIBS[0][1] + 5.5, RIBS[1][0] - 6.0]
FOOT_SCREW_S = (12.0, 24.0)
TABS = ((-66.0, -40.0), (18.0, 44.0))    # resortes: raíz -> punta (26 mm)
HOOK_X0 = 46.0


def _yz_poly_lbox_lip(pts_st, x0, x1):
    """prisma en X a partir de puntos (s, t) locales"""
    return yz_prism([(-t, s) for s, t in pts_st], x0, x1)


def cuerpo_local():
    x0, x1 = XA - WALL, XB + WALL
    c = lbox(x0, x1, S_LOW, S1 + WALL, TB, T0)                       # placa trasera
    c = c.union(lbox(x0, x1, S_LOW, S0, TB, T1 + LIP_T))             # zócalo
    c = c.union(lbox(x0, x1, S1, S1 + WALL, TB, T1 + LIP_T))         # pared superior
    # labios con chaflán a 45° (se imprimen sin voladizo)
    c = c.union(_yz_poly_lbox_lip([(S0 - 0.01, T1 - CH), (S0 + CH, T1), (S0 + LIP_REACH, T1),
                                   (S0 + LIP_REACH, T1 + LIP_T), (S0 - 0.01, T1 + LIP_T)], x0, x1))
    c = c.union(_yz_poly_lbox_lip([(S1 + 0.01, T1 - CH), (S1 - CH, T1), (S1 - LIP_REACH, T1),
                                   (S1 - LIP_REACH, T1 + LIP_T), (S1 + 0.01, T1 + LIP_T)], x0, x1))
    c = c.union(lbox(XA - WALL, XA, S_LOW, S1 + WALL, TB, T1 + LIP_T))   # tope trasero
    # recortes: botones, USB-C, ventana
    c = c.cut(lbox(XB - 95.0, XB - 30.0, S1 - LIP_REACH - 0.01, S1 + WALL + 1, TB - 1, T1 + LIP_T + 1))
    c = c.cut(lbox(XA - WALL - 1, XA + 0.01, S0 + S.PH_W / 2 - 7, S0 + S.PH_W / 2 + 7, T0 + 0.8, T1 + LIP_T + 1))
    c = c.cut(lbox(-28.0, 12.0, 14.0, 62.0, TB - 1, T0 + 1))
    # resortes (afinados desde arriba: la cara de la cama queda plana)
    sm = S0 + S.PH_W / 2
    for fx0, fx1 in TABS:
        c = c.cut(lbox(fx0, fx1 + 1.0, sm - 7.0, sm - 6.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx0, fx1 + 1.0, sm + 6.0, sm + 7.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx1, fx1 + 1.0, sm - 7.0, sm + 7.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx0, fx1 + 1.0, sm - 6.01, sm + 6.01, TB + TAB_T, T0 + 1))
        bump = (cq.Workplane("XY").circle(2.8).extrude(10.0).translate((fx1 - 3.2, -(T0 + 1.6 - 2.8), sm - 5.0))
                .intersect(lbox(fx1 - 6.5, fx1, sm - 5.0, sm + 5.0, TB + TAB_T - 0.01, T0 + 1.6)))
        c = c.union(bump)
    # gancho delantero
    c = c.cut(lbox(HOOK_X0, XB + WALL + 1, sm - 7.0, sm - 6.0, TB - 1, T0 + 1))
    c = c.cut(lbox(HOOK_X0, XB + WALL + 1, sm + 6.0, sm + 7.0, TB - 1, T0 + 1))
    c = c.cut(lbox(HOOK_X0, XB + WALL + 1, sm - 6.01, sm + 6.01, TB + TAB_T, T0 + 1))
    hk = (cq.Workplane("XY").polyline([(XB, TB + TAB_T - 0.01), (XB, T0 + 2.5), (XB + 0.8, T0 + 2.5),
                                        (XB + WALL, TB + TAB_T + 0.6), (XB + WALL, TB + TAB_T - 0.01)])
          .close().extrude(12.0))
    c = c.union(hk.mirror("XZ").translate((0, 0, sm - 6.0)))
    # agujeros para atornillar las orejas (avellanados del lado del teléfono)
    for xs in FOOT_SCREW_X:
        for ss in FOOT_SCREW_S:
            c = c.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.7, 6.0, cq.Vector(xs, -(T0 + 0.5), ss), cq.Vector(0, 1, 0))))
            c = c.cut(cq.Workplane("XY").add(cq.Solid.makeCone(3.3, 1.7, 1.6, cq.Vector(xs, -(T0 + 0.01), ss), cq.Vector(0, 1, 0))))
    return c


def oreja_local(i):
    rx0, rx1 = RIBS[i]
    circles = [(0.0, 0.0, S.RIB_PB)]
    for al in range(int(S.TH_L - S.PHI_MAX) - 6, int(S.TH_L - S.PHI_MIN) + 7, 3):
        s, t = slot_pts(al)
        circles.append((-t, s, S.RIB_SB))
    for al in range(int(S.TH_L - S.PHI_MAX) - 3, int(S.TH_L - S.PHI_MIN) + 4, 3):
        a = math.radians(al)
        circles.append((-(S.R_SLOT + 10.0) * math.sin(a), (S.R_SLOT + 10.0) * math.cos(a), 2.5))
    rects = [(-TB, -FOOT_T0, S_LOW, FOOT_S[1])]           # se apoya en la cara interna de la placa (t = 7)
    from shapely.geometry import Polygon, box as sbox
    poly = Polygon(hull_pts(circles, rects)).intersection(sbox(-TB, S_LOW, 100, 200))
    prof = list(poly.exterior.coords)[:-1]
    o = yz_prism(prof, rx0, rx1)
    fx0, fx1 = FEET_X[i]
    o = o.union(lbox(fx0, fx1, FOOT_S[0], FOOT_S[1], FOOT_T0, FOOT_T1))     # pie
    # pivote y ranura
    o = o.cut(x_cyl(S.PIN_HOLE / 2, rx0 - 1, rx1 + 1, 0, 0))
    for al in [S.TH_L - S.PHI_MAX + k * 0.5 for k in range(int((S.PHI_MAX - S.PHI_MIN) / 0.5) + 1)]:
        s, t = slot_pts(al)
        o = o.cut(x_cyl(S.TS_HOLE / 2, rx0 - 1, rx1 + 1, -t, s))
    # agujeros guía para los autorroscantes M3
    for ss in FOOT_SCREW_S:
        o = o.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(1.25, 6.0, cq.Vector(FOOT_SCREW_X[i], -(TB + 0.5), ss), cq.Vector(0, 1, 0))))
    # escala (solo en la oreja delantera, cara que mira hacia atrás)
    if i == 1:
        for phi in range(int(S.PHI_MIN), int(S.PHI_MAX) + 1, 5):
            al = math.radians(S.TH_L - phi)
            ln = 3.5 if phi % 10 == 0 else 2.0
            r0 = S.R_SLOT + 9.5
            s0, t0 = r0 * math.cos(al), r0 * math.sin(al)
            s1, t1 = (r0 + ln) * math.cos(al), (r0 + ln) * math.sin(al)
            ang = math.degrees(math.atan2(s1 - s0, -(t1 - t0)))
            mk = (cq.Workplane("YZ").center((-t0 - t1) / 2, (s0 + s1) / 2).slot2D(ln + 0.9, 0.9, angle=ang)
                  .extrude(0.6).translate((rx0 - 0.01, 0, 0)))
            o = o.cut(mk)
    return o


def con_huelgos(sol):
    phis = [S.PHI_MIN - 2 + 0.5 * k for k in range(int((S.PHI_MAX - S.PHI_MIN + 4) / 0.5) + 1)]
    return S._swept_cut(sol, S.keepout_groups(), phis)


def telefono_local():
    return lbox(XA + 0.3, XA + 0.3 + S.PH_L, S0 + 0.1, S0 + 0.1 + S.PH_W, T1 - S.PH_T, T1)
