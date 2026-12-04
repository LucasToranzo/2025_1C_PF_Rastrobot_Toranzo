"""
Soporte de cámara (Moto G7 Play) — Rastrojero, lateral derecho (acompañante).
Ejes del carro (igual que rastrojero_chasis.py v6): X+ adelante, Y+ izquierda, Z+ arriba,
origen en el centro de la huella, Z=0 = base del piso 0. Lado derecho = Y negativa.

Piezas:
  C1_base_camara  -> se atornilla a la caja con los 2 tornillos existentes (-20,-80) y (18,-81),
                     pestaña que baja por el costado, 2 orejas (cheeks) con el pivote.
  C2_cuna_camara  -> cuna cerrada para el teléfono (entra deslizando desde adelante, traba con gancho),
                     inclinación regulable 20–50° (nominal 35°) con pivote + ranura en arco.

Local de la cuna: origen en el pivote P, x = X del carro, s = a lo largo del teléfono "hacia arriba",
t = normal hacia afuera (lado cámara). Con phi = 0 la cuna queda vertical.
"""
import math
import cadquery as cq

# ---------------------------------------------------------------- teléfono (medido)
PH_L, PH_W, PH_T = 147.0, 71.5, 8.0
CL_L, CL_W, CL_T = 0.6, 0.5, 0.6          # holguras (largo, ancho, espesor)
LENS_FROM_TOP = 23.0                       # centro del lente al borde corto de arriba (va adelante)

# ---------------------------------------------------------------- carro (v6)
ZT2 = 95.0                 # superficie de la caja (tapa azul)
YE = -87.0                 # costado derecho
SCREWS = [(-20.0, -80.0), (18.0, -81.0)]
POST = (-16.0, -12.5, -82.6, -78.6)        # parante delantero de la puerta (x0,x1,y0,y1)

# ---------------------------------------------------------------- pivote y regulación
PU, PZ = 85.0, 108.5       # pivote: 85 mm del eje (2 mm adentro del costado), 13,5 mm sobre la caja
PHI_NOM = 35.0
PHI_MIN, PHI_MAX = 20.0, 50.0
R_SLOT = 20.0              # radio de la ranura de regulación
TH_L = 320.0               # dirección fija del tornillo de traba (desde la vertical hacia afuera)
CLEAR = 3.4
# tornillería IMPRESA
PIN_D, PIN_HOLE, PIN_HEAD_D, PIN_HEAD_H = 6.0, 6.3, 9.0, 2.4      # pasador del pivote
TS_D, TS_P, TS_HOLE = 7.8, 1.25, 8.6        # tornillo de traba M8x1,25 impreso (rosca externa 7,8)
NUT_MAJ = 8.3                               # rosca interna de la tuerca impresa
NUT8_F, NUT8_H, NUT8_POCKET = 13.0, 5.0, 5.4
KNOB_D, KNOB_H = 18.0, 7.0
RIB_PB, RIB_SB = 6.0, 7.5                   # radios de material alrededor del pivote / ranura (cuna)
CHEEK_PB = (7.0, 6.3)                       # radio alrededor del pivote en las orejas (trasera, delantera)
CHEEK_LB = 9.5                              # radio alrededor de la tuerca de traba
CHEEK_T = 8.0

# ---------------------------------------------------------------- cuna (local)
TB = 7.0                   # cara interna de la placa trasera (lado pantalla)
BP = 3.0                   # espesor placa trasera
T0 = TB + BP               # cara de la pantalla
T1 = T0 + PH_T + CL_T      # cara de los labios (lado cámara)
LIP_T, LIP_W = 2.5, 3.0
S_LOW = -6.0               # fondo del zócalo (plano de impresión)
S0 = 3.0                   # apoyo del borde inferior del teléfono
S1 = S0 + PH_W + CL_W      # borde superior
WALL = 3.0
XA = -71.0                 # comienzo del alojamiento (extremo de abajo del teléfono, atrás)
XB = XA + PH_L + CL_L      # fin del alojamiento (arriba del teléfono, adelante)
RIBS = [(XA - WALL, XA), (-40.0, -36.0)]  # orejas de la cuna (la trasera es la pared del extremo)
GAP = 0.4
CHEEKS = [(XA - WALL - GAP - CHEEK_T, XA - WALL - GAP), (-36.0 + GAP, -36.0 + GAP + CHEEK_T)]

# base
BX0, BX1 = CHEEKS[0][0], 24.0
BY_OUT, BY_IN = -90.7, -75.6
BT = 5.0
FL_Z0 = 82.0


def P_car():
    return (0.0, -PU, PZ)


def L_car():
    a = math.radians(TH_L)
    u = PU + R_SLOT * math.sin(a)
    z = PZ + R_SLOT * math.cos(a)
    return (-u, z)


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def lbox(x0, x1, s0, s1, t0, t1):
    """caja en coordenadas locales de la cuna (Y_loc = -t, Z_loc = s)"""
    return box(x0, x1, -t1, -t0, s0, s1)


def yz_prism(pts_yz, x0, x1):
    """prisma a lo largo de X a partir de un polígono (y, z)"""
    return (cq.Workplane("YZ").polyline(pts_yz).close().extrude(x1 - x0).translate((x0, 0, 0)))


def hull_pts(circles, rects=(), n=48):
    """envolvente convexa (2D) de círculos [(a,b,r)] y rectángulos [(a0,a1,b0,b1)]"""
    pts = []
    for a, b, r in circles:
        for i in range(n):
            th = 2 * math.pi * i / n
            pts.append((a + r * math.cos(th), b + r * math.sin(th)))
    for a0, a1, b0, b1 in rects:
        pts += [(a0, b0), (a1, b0), (a1, b1), (a0, b1)]
    pts = sorted(set((round(p[0], 4), round(p[1], 4)) for p in pts))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def x_cyl(r, x0, x1, y, z):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


def x_hex(flats, x0, x1, y, z, rot=30.0):
    """hexágono a lo largo de X; rot=30 deja una cara plana arriba/abajo en Z del carro (imprime como puente)"""
    h = cq.Workplane("YZ").polygon(6, flats / math.cos(math.pi / 6)).extrude(x1 - x0)
    return h.rotate((0, 0, 0), (1, 0, 0), rot).translate((x0, y, z))


def local_to_car(solid, phi):
    return solid.rotate((0, 0, 0), (1, 0, 0), phi).translate(P_car())


# ================================================================ CUNA (local)
def slot_pts(alpha):
    a = math.radians(alpha)
    return (R_SLOT * math.cos(a), R_SLOT * math.sin(a))     # (s, t)


def rib_profile_local():
    """perfil (Y_loc, Z_loc) = (-t, s) de una oreja de la cuna"""
    circles = [(0.0, 0.0, RIB_PB)]
    for al in range(int(TH_L - PHI_MAX) - 6, int(TH_L - PHI_MIN) + 7, 3):
        s, t = slot_pts(al)
        circles.append((-t, s, RIB_SB))
    for al in range(int(TH_L - PHI_MAX) - 3, int(TH_L - PHI_MIN) + 4, 3):   # franja de la escala
        a = math.radians(al)
        circles.append((-(R_SLOT + 10.0) * math.sin(a), (R_SLOT + 10.0) * math.cos(a), 2.5))
    rects = [(-(TB + BP), -TB, S_LOW, 30.0)]          # se pega a la placa trasera
    from shapely.geometry import Polygon, box as sbox
    poly = Polygon(hull_pts(circles, rects)).intersection(sbox(-100, S_LOW, 100, 200))
    return list(poly.exterior.coords)[:-1]


def cuna_local():
    x0, x1 = XA - WALL, XB + WALL
    c = lbox(x0, x1, S_LOW, S1 + WALL, TB, T0)                       # placa trasera
    c = c.union(lbox(x0, x1, S_LOW, S0, TB, T1 + LIP_T))             # zócalo / apoyo inferior
    c = c.union(lbox(x0, x1, S1, S1 + WALL, TB, T1 + LIP_T))         # pared superior
    c = c.union(lbox(x0, x1, S0, S0 + LIP_W, T1, T1 + LIP_T))        # labio inferior (lado cámara)
    c = c.union(lbox(x0, x1, S1 - LIP_W, S1, T1, T1 + LIP_T))        # labio superior
    c = c.union(lbox(XA - WALL, XA, S_LOW, S1 + WALL, TB, T1 + LIP_T))   # pared del extremo trasero
    # orejas con pivote y ranura
    prof = rib_profile_local()
    for rx0, rx1 in RIBS:
        c = c.union(yz_prism(prof, rx0, rx1))
    # ---- recortes
    # botones (borde superior, desde 30 hasta 95 mm del extremo de arriba)
    c = c.cut(lbox(XB - 95.0, XB - 30.0, S1 - LIP_W - 0.01, S1 + WALL + 1, TB - 1, T1 + LIP_T + 1))
    # USB-C (extremo trasero = abajo del teléfono)
    c = c.cut(lbox(XA - WALL - 1, XA + 0.01, S0 + PH_W / 2 - 7, S0 + PH_W / 2 + 7, T0 + 0.8, T1 + LIP_T + 1))
    # ventana en la placa trasera (ver la pantalla)
    c = c.cut(lbox(-28.0, 12.0, 14.0, 62.0, TB - 1, T0 + 1))
    # pivote y ranura
    for rx0, rx1 in RIBS:
        c = c.cut(x_cyl(PIN_HOLE / 2, rx0 - 1, rx1 + 1, 0, 0))
        for al in [TH_L - PHI_MAX + i * 0.5 for i in range(int((PHI_MAX - PHI_MIN) / 0.5) + 1)]:
            s, t = slot_pts(al)
            c = c.cut(x_cyl(TS_HOLE / 2, rx0 - 1, rx1 + 1, -t, s))
    # marcas de ángulo en la cara trasera de la oreja delantera (se leen contra el tornillo de traba)
    rx0 = RIBS[1][0]
    for phi in range(int(PHI_MIN), int(PHI_MAX) + 1, 5):
        al = math.radians(TH_L - phi)
        ln = 3.5 if phi % 10 == 0 else 2.0
        r0 = R_SLOT + 9.5                         # por fuera de la perilla (Ø18)
        s0, t0 = r0 * math.cos(al), r0 * math.sin(al)
        s1, t1 = (r0 + ln) * math.cos(al), (r0 + ln) * math.sin(al)
        ang = math.degrees(math.atan2(s1 - s0, -(t1 - t0)))
        mk = (cq.Workplane("YZ").center((-t0 - t1) / 2, (s0 + s1) / 2).slot2D(ln + 0.9, 0.9, angle=ang)
              .extrude(0.6).translate((rx0 - 0.01, 0, 0)))
        c = c.cut(mk)
    # ---- resortes que empujan el teléfono contra los labios (absorben 7–8,3 mm de espesor)
    sm = S0 + PH_W / 2
    for fx0, fx1 in ((-66.0, -46.0), (20.0, 40.0)):        # raíz en fx0, punta en fx1
        c = c.cut(lbox(fx0, fx1 + 1.0, sm - 7.0, sm - 6.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx0, fx1 + 1.0, sm + 6.0, sm + 7.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx1, fx1 + 1.0, sm - 7.0, sm + 7.0, TB - 1, T0 + 1))
        c = c.cut(lbox(fx0, fx1 + 1.0, sm - 6.01, sm + 6.01, TB - 1, T0 - 1.8))   # lengüeta de 1,8 mm
        bump = (cq.Workplane("XY").circle(2.2).extrude(10.0).translate((fx1 - 2.6, -T0, sm - 5.0))
                .intersect(lbox(fx1 - 6, fx1, sm - 5.0, sm + 5.0, T0 - 1.0, T0 + 1.6)))
        c = c.union(bump)
    # ---- gancho delantero (traba al deslizar el teléfono desde adelante)
    gx0 = 46.0
    c = c.cut(lbox(gx0, XB + WALL + 1, sm - 7.0, sm - 6.0, TB - 1, T0 + 1))
    c = c.cut(lbox(gx0, XB + WALL + 1, sm + 6.0, sm + 7.0, TB - 1, T0 + 1))
    c = c.cut(lbox(gx0, XB + WALL + 1, sm - 6.01, sm + 6.01, TB - 1, T0 - 1.8))
    # perfil del gancho en (x, t): cara vertical en x = XB, rampa hacia adelante
    hk = (cq.Workplane("XY").polyline([(XB, T0 - 0.01), (XB, T0 + 2.5), (XB + 0.8, T0 + 2.5), (XB + WALL, T0 - 0.01)])
          .close().extrude(12.0))                                     # (X, Y=t, Z=s 0..12)
    hk = hk.mirror("XZ").translate((0, 0, sm - 6.0))                  # Y = -t
    c = c.union(hk)
    return c


# ================================================================ BASE (carro)
def cheek_profile(i):
    ly, lz = L_car()
    from shapely.geometry import Polygon, box as sbox
    pts = hull_pts([(-PU, PZ, CHEEK_PB[i]), (ly, lz, CHEEK_LB)],
                   [(-PU, BY_IN, ZT2, ZT2 + BT), (BY_OUT, -PU, ZT2, PZ + 9.5)])
    poly = Polygon(pts).intersection(sbox(BY_OUT, -1000, 1000, 1000))     # no pasa la cara de apoyo (cama)
    return list(poly.exterior.coords)[:-1]


def base():
    b = box(BX0, BX1, BY_OUT, BY_IN, ZT2, ZT2 + BT)                      # placa sobre la caja
    b = b.union(box(BX0, BX1, BY_OUT, YE - 0.2, FL_Z0, ZT2 + BT))        # pestaña por el costado
    # orejas
    ly, lz = L_car()
    for i, (cx0, cx1) in enumerate(CHEEKS):
        b = b.union(yz_prism(cheek_profile(i), cx0, cx1))
    # pivote (pasador impreso) y traba (tornillo M8 impreso + tuerca impresa en la cara exterior)
    for i, (cx0, cx1) in enumerate(CHEEKS):
        b = b.cut(x_cyl(PIN_HOLE / 2, cx0 - 1, cx1 + 1, -PU, PZ))
        b = b.cut(x_cyl(TS_HOLE / 2, cx0 - 1, cx1 + 1, ly, lz))
        if i == 0:      # trasera: cabeza del pasador embutida y tuerca del lado de afuera (atrás)
            b = b.cut(x_cyl(PIN_HEAD_D / 2 + 0.3, cx0 - 1, cx0 + PIN_HEAD_H + 0.2, -PU, PZ))
            b = b.cut(x_hex(NUT8_F + 0.3, cx0 - 1, cx0 + NUT8_POCKET, ly, lz))
        else:           # delantera: tuerca del lado de afuera (adelante)
            b = b.cut(x_hex(NUT8_F + 0.3, cx1 - NUT8_POCKET, cx1 + 1, ly, lz))
    # bisagra de la puerta TRASERA (queda): despeje
    b = b.cut(box(BX0 - 1, -80.4, -83.6, -50.0, ZT2 - 1, 102.6))
    # tornillos a la caja (ranura ±1,5 en X) con avellanado plano para la cabeza
    for x, y in SCREWS:
        b = b.cut(cq.Workplane("XY").slot2D(3.0 + CLEAR, CLEAR).extrude(BT + 2).translate((x, y, ZT2 - 1)))
        b = b.cut(cq.Workplane("XY").slot2D(3.0 + 6.5, 6.5).extrude(BT).translate((x, y, ZT2 + 1.6)))   # quedan 1,6 mm
    # parante de la puerta
    x0, x1, y0, y1 = POST
    b = b.cut(box(x0 - 1.0, x1 + 1.2, y0 - 0.6, BY_IN + 1, ZT2 - 1, ZT2 + BT + 1))
    return b


def cuna(phi=PHI_NOM):
    return local_to_car(cuna_local(), phi)


def telefono(phi=PHI_NOM):
    ph = lbox(XA + 0.3, XA + 0.3 + PH_L, S0 + 0.1, S0 + 0.1 + PH_W, T1 - PH_T, T1)
    return local_to_car(ph, phi)


def lente(phi=PHI_NOM):
    s = S0 + PH_W / 2
    t = T1
    x = XB - 0.3 - LENS_FROM_TOP
    f = math.radians(phi)
    u = PU + s * math.sin(f) + t * math.cos(f)
    z = PZ + s * math.cos(f) - t * math.sin(f)
    return (x, -u, z)


# ================================================================ HUELGOS (barrido de la rotación)
def _swept_cut(cradle_local, groups, phis, clr=0.6):
    """resta de la cuna (local) el barrido de los volúmenes fijos (prismas en X) para todo el rango de giro.
    groups: [(poligono_yz_carro, x0, x1)]"""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from shapely import affinity
    py, pz = -PU, PZ
    for grp in groups:
        pts, x0, x1 = grp[:3]
        xc = grp[3] if len(grp) > 3 else clr
        base_poly = Polygon(pts).buffer(clr, join_style=2)
        polys = []
        for phi in phis:
            p = affinity.translate(base_poly, -py, -pz)
            p = affinity.rotate(p, -phi, origin=(0, 0))       # (Y, Z) en el plano YZ, mismo sentido que rotate X
            polys.append(p)
        u = unary_union(polys).simplify(0.05)
        geoms = [u] if u.geom_type == "Polygon" else list(u.geoms)
        for g in geoms:
            ext = list(g.exterior.coords)[:-1]
            cradle_local = cradle_local.cut(yz_prism(ext, x0 - xc, x1 + xc))
    return cradle_local


def keepout_groups():
    ly, lz = L_car()
    g = []
    # placa + pestaña de la base (contorno en YZ)
    g.append(([(BY_OUT, FL_Z0), (YE - 0.2, FL_Z0), (YE - 0.2, ZT2), (BY_IN, ZT2), (BY_IN, ZT2 + BT), (BY_OUT, ZT2 + BT)], BX0, BX1))
    # orejas de la base
    for i, (cx0, cx1) in enumerate(CHEEKS):
        g.append((cheek_profile(i), cx0, cx1, 0.0))
    # carro: todo lo que está dentro de la huella por debajo de la superficie de la caja
    g.append(([(YE - 0.3, -10), (30, -10), (30, ZT2 + 0.2), (YE - 0.3, ZT2 + 0.2)], -95.0, 95.0))
    # carro: franja junto a la cabina + guardabarros (desde x = -12.6 hacia adelante)
    g.append(([(YE - 0.3, ZT2), (-74.4, ZT2), (-74.4, 175), (YE - 0.3, 175)], -12.6, 95.0))
    return g


def cuna_final():
    phis = [PHI_MIN - 2 + 0.5 * i for i in range(int((PHI_MAX - PHI_MIN + 4) / 0.5) + 1)]
    return _swept_cut(cuna_local(), keepout_groups(), phis)
