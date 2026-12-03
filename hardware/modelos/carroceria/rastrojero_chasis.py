"""
Rastrojero Bot — Carrocería modular (paramétrica, CadQuery)
Ejes: X+ = adelante, Y+ = izquierda, Z+ = arriba. Origen = centro de la huella, Z=0 = base del piso 0.
Unidades: mm.

Piezas:
  P0_piso0_potencia   -> drivers L298N, bucks XL4015, batería, fusible/llave
  P1_piso1_logica     -> 2 placas expansión ESP32 38p (violetas), XL4016, A4988
  P2_carroceria       -> superficie/caja del Rastrojero + cabina (NEMA17 en techo) + capó (SG90) + barandas
  A1_soporte_hcsr04   -> va en el horn del SG90
  A2_soporte_ir       -> módulo 5 IR en hilera, abajo adelante (se atornilla al frente del piso 0)

v3: trompa R45, parrilla de 3 franjas, faros junto a la parrilla, paragolpes curvo.
v2: contorno común con trompa redondeada, parrilla continua piso1+carrocería, caja abierta atrás, piso 0 sin recortes.
"""
import cadquery as cq
import math
from ime_logo import ime_badge

# ---------------------------------------------------------------- PARÁMETROS
L = 174.0          # largo (X) — entra en cama 180x180
W = 174.0          # ancho (Y) — cuadrado, igual que el wheelbase/trocha 180x180
T = 3.0            # espesor de pared
RC = 6.0           # radio de aristas verticales exteriores
CLR = 0.3          # holgura de encastres

# Contorno común a los 3 módulos: trasera en X=-87, frente de carrocería en X=XF
# (paragolpes y faros sobresalen hasta X=+87). Esquinas delanteras muy redondeadas = trompa.
XF = 84.0          # cara frontal de los módulos
RF = 45.0          # radio esquinas delanteras (trompa redonda en planta; tramo recto = ancho de parrilla)
RR = 8.0           # radio esquinas traseras

# Parrilla estilo Rastrojero: abertura redondeada + 3 franjas tubulares con "bigotes" (todo en el piso 1)
GR_Y = 40.0                    # semiancho de la abertura
GR_Z0, GR_Z1 = 14.0, 41.0      # alto de la abertura (relativo a la base del piso 1)
GR_DEPTH = 1.2                 # rebaje de la abertura (queda 1.8 mm de fondo con ranuras de ventilación)
BAR_R = 2.8                    # radio de las franjas
BAR_ZS = (19.0, 27.5, 36.0)    # alturas de las 3 franjas (relativo al piso 1)
BAR_HALF = 47.0                # semilargo de las franjas (llegan al guardabarros)
HEAD_Y, HEAD_Z = 62.0, 28.0    # faros (LED 5 mm), Z relativo al piso 1

H0, F0 = 47.0, 4.0   # piso 0: alto total, espesor de piso (batería 40 mm de alto + 3 mm de aire)
H1, F1 = 44.0, 4.0   # piso 1
PL2 = 4.0            # espesor de la tapa/caja (piso "3")

# encastre lengüeta/ranura entre pisos
RIDGE_IN, RIDGE_OUT = 1.6, 3.0   # la lengüeta ocupa de -1.6 a -3.0 mm del borde exterior
RIDGE_H = 2.2
GROOVE_D = RIDGE_H + 0.4

# Batería 5S (21700) — el usuario dio 110x20; se asume 110 x 70 x 21
BAT_L, BAT_W, BAT_H = 110.0, 70.0, 40.0   # medida confirmada (110 x 70, 40 de alto)
BAT_CX = -2.0      # corrida 2 mm atrás para que entren los dos XL4015 en los extremos
# L298N
L298_HOLE = 37.0
L298_Y = 60.0
# XL4015 (51 x 26.3)
XL15 = (26.3, 51.0)
# Placa expansión ESP32 38 pines (violeta) 78 x 53
ESPB = (77.0, 54.0)     # medido
ESP_CX, ESP_CY = -54.2, 42.7   # placas ESP32 GIRADAS 90° (78 en Y), contra la pared trasera, USB a los costados
# Placa de potencia (perforada 100x100 cortada en la fila 30 -> 80 x 100), frente del piso 1
PB = (80.0, 100.0)              # X, Y
PB_C = (18.0, -25.0)
XL16 = (64.0, 47.0)    # medido (26 de alto)             # XL4016 (X, Y)
XL16_C = (14.0, 50.5)
A49_C = (70.0, 41.0)            # zona A4988 (grilla)
# NEMA17
NEMA = 42.3
NEMA_HOLE = 31.0
# SG90
SG_BODY = (22.8, 12.2)
SG_TAB_HOLE = 27.8
SG_CX = 62.0
# HC-SR04
HC_SPACING = 26.0

# Tornillos (autorroscantes M3 / M3 con tuerca)
PILOT = 2.6
CLEAR = 3.4

# Alturas globales
Z1 = H0              # base piso 1
Z2 = H0 + H1         # base carrocería
GR_Z0, GR_Z1 = Z1 + GR_Z0, Z1 + GR_Z1
BAR_ZS = tuple(Z1 + z for z in BAR_ZS)
HEAD_Z = Z1 + HEAD_Z

# ---------------------------------------------------------------- HELPERS
def box(lx, ly, lz, x=0, y=0, z=0):
    return cq.Workplane("XY").box(lx, ly, lz, centered=(True, True, False)).translate((x, y, z))

def cyl(r, h, x=0, y=0, z=0):
    return cq.Workplane("XY").circle(r).extrude(h).translate((x, y, z))

def slot(lx, ly, h, x=0, y=0, z=0, ang=0):
    """ranura redondeada, largo lx en X (antes de rotar)"""
    s = cq.Workplane("XY").slot2D(lx, ly).extrude(h)
    if ang:
        s = s.rotate((0, 0, 0), (0, 0, 1), ang)
    return s.translate((x, y, z))

def outline_wire(rf=None):
    w = box(XF + L / 2, W, 1, (XF - L / 2) / 2, 0, 0)
    w = w.edges("|Z and >X").fillet(RF if rf is None else rf).edges("|Z and <X").fillet(RR)
    return w.faces("<Z").val().outerWire()

def off(wire, d):
    return wire.offset2D(d, "arc")[0]

def prism(wire, z0, h):
    f = cq.Face.makeFromWires(wire)
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, h))).translate((0, 0, z0))

def ring(wire, d_out, d_in, z0, h):
    return prism(off(wire, d_out), z0, h).cut(prism(off(wire, d_in), z0, h))

def grid(xs, ys, exclude=(), rmin=7.0):
    pts = []
    for x in xs:
        for y in ys:
            if all(math.hypot(x - ex, y - ey) >= rmin for ex, ey in exclude):
                pts.append((x, y))
    return pts

def holes(solid, pts, d, z0, h):
    for x, y in pts:
        solid = solid.cut(cyl(d / 2, h, x, y, z0))
    return solid

def inside(pts, margin):
    """filtra puntos que quedan dentro del contorno con un margen (mm) a la pared exterior"""
    sol = prism(off(WSQ, -margin), -1, 2).val()
    return [(x, y) for x, y in pts if sol.isInside(cq.Vector(x, y, 0))]

def mirror4(x, y):
    return [(sx * x, sy * y) for sx in (1, -1) for sy in (1, -1)]

def ridge(wire, z_top):
    return ring(wire, -RIDGE_IN, -RIDGE_OUT, z_top, RIDGE_H)

def groove(wire, z_bot):
    return ring(wire, -RIDGE_IN + CLR, -RIDGE_OUT - CLR, z_bot - 0.01, GROOVE_D)

WSQ = outline_wire()       # contorno común (piso 0, piso 1, carrocería)
W0 = WSQ

def xbar(r, y0, y1, x, z):
    """cilindro horizontal a lo largo de Y"""
    return cq.Workplane("XZ").circle(r).extrude(y1 - y0).translate((x, y1, z))

def trompa_baja(p):
    """parrilla de 3 franjas + faros + giros + paragolpes sobre el frente del piso 1"""
    interior = prism(off(WSQ, -T + 0.01), Z1 - 1, H1 + 5)
    rec = box(GR_DEPTH + 2, 2 * GR_Y, GR_Z1 - GR_Z0, XF - GR_DEPTH + 1, 0, GR_Z0).edges("|X").fillet(7)
    p = p.cut(rec)
    gaps = [(GR_Z0 + 1.5, BAR_ZS[0] - BAR_R - 0.6)] + \
           [(a + BAR_R + 0.6, b - BAR_R - 0.6) for a, b in zip(BAR_ZS[:-1], BAR_ZS[1:])] + \
           [(BAR_ZS[-1] + BAR_R + 0.6, GR_Z1 - 1.5)]
    for g0, g1 in gaps:
        for ya, yb in ((2.5, 19.0), (21.5, GR_Y - 4.0)):
            for sy in (1, -1):
                p = p.cut(box(6, yb - ya, g1 - g0, XF - 3, sy * (ya + yb) / 2, g0))
    p = p.union(box(GR_DEPTH + 0.1, 4, GR_Z1 - GR_Z0, XF - GR_DEPTH / 2, 0, GR_Z0).edges(">X and |Z").fillet(1.2))
    # marco de la parrilla (une la nariz del capó con el paragolpes)
    rim = box(4, 2 * GR_Y + 7, GR_Z1 - GR_Z0 + 6, XF - 0.5, 0, GR_Z0 - 3).edges("|X").fillet(9)
    rim = rim.cut(box(6, 2 * GR_Y, GR_Z1 - GR_Z0, XF, 0, GR_Z0).edges("|X").fillet(7))
    rim = rim.intersect(box(10, 200, Z2 - Z1, XF, 0, Z1)).edges(">X").fillet(0.8)
    p = p.union(rim.cut(interior))
    p = p.union(fender_skirt())
    for z in BAR_ZS:
        bar = xbar(BAR_R, -BAR_HALF, BAR_HALF, XF - GR_DEPTH, z).faces("|Y").edges().fillet(BAR_R * 0.9)
        p = p.union(bar.cut(interior))
    for sy in (1, -1):
        y = sy * HEAD_Y
        pod = cq.Workplane("YZ").circle(8.5).extrude(XF + 3.5 - 60).translate((60, y, HEAD_Z)).faces(">X").edges().fillet(1.5)
        p = p.union(pod.cut(interior))
        p = p.cut(cq.Workplane("YZ").circle(6.2).extrude(3).translate((XF + 1.5, y, HEAD_Z)))
        p = p.cut(cq.Workplane("YZ").circle(2.6).extrude(40).translate((XF - 35, y, HEAD_Z)))
        tz = Z1 + 16.5
        tp = cq.Workplane("YZ").circle(4).extrude(XF + 2.5 - 60).translate((60, y, tz)).faces(">X").edges().fillet(1)
        p = p.union(tp.cut(interior))
        p = p.cut(cq.Workplane("YZ").circle(2.6).extrude(40).translate((XF - 35, y, tz)))
    lim = box(60, 144, 30, XF, 0, Z1 - 5)
    bump = None
    for dz, h, o in ((0, 1.6, 1.6), (1.6, 6.0, 2.8), (7.6, 1.6, 1.6)):
        layer = prism(off(WSQ, o), Z1 + 3 + dz, h).cut(prism(off(WSQ, -0.5), Z1 + 3 + dz - 1, h + 2))
        bump = layer if bump is None else bump.union(layer)
    bump = bump.intersect(lim)
    for sy in (1, -1):
        ov = box(6, 9, 17, XF, sy * 30, Z1).edges("|Z and >X").fillet(3)
        ov = ov.intersect(box(10, 12, 22, XF + 3 - 5, sy * 30, Z1 - 1))
        ov = ov.cut(prism(off(WSQ, -0.5), Z1 - 1, H1 + 2))
        bump = bump.union(ov)
    p = p.union(bump)
    return p

FEN_BULGE = 2.5     # cuánto sobresale el guardabarros (frente/esquina) respecto del contorno base
FEN_Y0 = 46.0       # comienzo del guardabarros en Y (|y|)
NOSE_X0 = 70.0      # donde empieza a caer la nariz del capó (detrás queda plano para el SG90)

def fender_plan(z0, h):
    """contorno en planta del guardabarros: contorno base + bulto, sin pasar |y| = W/2"""
    return prism(off(WSQ, FEN_BULGE), z0, h).intersect(box(400, W, h + 2, 0, 0, z0 - 1))

def side_profile(pts_xz, y_half=100):
    """sólido extruido en Y a partir de un perfil cerrado (x, z)"""
    return cq.Workplane("XZ").polyline(pts_xz).close().extrude(y_half, both=True)

def side_spline(start, pts, end_pts, tangents=None, y_half=100):
    wp = cq.Workplane("XZ").moveTo(*start).spline(pts, includeCurrent=True, tangents=tangents)
    for q in end_pts:
        wp = wp.lineTo(*q)
    return wp.close().extrude(y_half, both=True)

def fender_skirt():
    """parte baja del guardabarros sobre el piso 1 (gris): esquina delantera abultada,
    borde trasero en curva que baja hacia el paragolpes"""
    zb = Z1 + 13.0                       # justo arriba del paragolpes
    shell = fender_plan(zb, Z2 - zb).cut(prism(off(WSQ, -0.5), zb - 1, H1 + 4))
    region = (cq.Workplane("XZ").moveTo(38, Z2).lineTo(XF + 10, Z2).lineTo(XF + 10, zb)
              .lineTo(66, zb).threePointArc((47, zb + 13), (38, Z2)).close().extrude(100, both=True))
    sk = shell.intersect(region)
    out = None
    for sy in (1, -1):
        part = sk.intersect(box(400, W / 2 - FEN_Y0, 100, 0, sy * (FEN_Y0 + W / 2) / 2, 0))
        out = part if out is None else out.union(part)
    return out

# posiciones de tornillos entre pisos
SCREW_01 = mirror4(44.0, 76.0)                         # piso1 -> piso0
SCREW_12 = [(-20.0, 80.0), (-20.0, -80.0), (18.0, 81.0), (18.0, -81.0)]   # carrocería -> piso1
WIRE_HOLES_0 = mirror4(70.0, 50.0)                     # pasacables de motores en piso 0

# ================================================================ PISO 0
def piso0():
    p = prism(WSQ, 0, H0).cut(prism(off(WSQ, -T), F0, H0))
    p = p.edges("<Z").chamfer(0.6)                       # anti pata de elefante
    p = p.union(ridge(WSQ, H0))

    # columnas para tornillos del piso 1
    for x, y in SCREW_01:
        p = p.union(cyl(4.5, H0 - F0, x, y, F0))
        p = p.cut(cyl(PILOT / 2, 14, x, y, H0 - 14 + 0.01))

    # cuna de batería (centro = mejor balance; brazo adelante, carga atrás)
    bx, by = BAT_L / 2 + CLR + 0.2, BAT_W / 2 + CLR + 0.5
    for s in (1, -1):
        # sin topes en los extremos: los XL4015 la limitan (quedan ~1 mm de juego)
        p = p.union(box(BAT_L - 30, 1.6, 5, BAT_CX, s * (by + 0.8), F0))      # guías laterales
    for x in (-40, 40):                                                       # ranuras velcro
        for s in (1, -1):
            p = p.cut(slot(22, 3, F0 + 2, BAT_CX + x, s * (by + 5), -1))

    # L298N x2 (izq/der, cada uno maneja su lado)
    for sy in (1, -1):
        for hx, hy in mirror4(L298_HOLE / 2, L298_HOLE / 2):
            p = p.union(cyl(3.5, 6, hx, sy * L298_Y + hy, F0))
            p = p.cut(cyl(1.4, F0 + 7, hx, sy * L298_Y + hy, -1))

    # XL4015 x2 (adelante: 9.5V motores / atrás: 5V lógica) — fijación con precintos
    for cx in (XF - T - XL15[0] / 2 - 0.2, -L / 2 + T + XL15[0] / 2 + 0.2):
        for dx in (-7, 7):
            for sy in (1, -1):
                p = p.cut(slot(5, 2.2, F0 + 2, cx + dx, sy * (XL15[1] / 2 + 2.5), -1))
        frame = box(XL15[0] + 3, XL15[1] + 3, 1.2, cx, 0, F0).cut(box(XL15[0] + 0.6, XL15[1] + 0.6, 2, cx, 0, F0))
        inner_edge = cx - math.copysign(XL15[0] / 2 + 0.3, cx)            # lado que mira a la batería: abierto
        frame = frame.cut(box(10, 80, 4, inner_edge - math.copysign(5, cx), 0, F0 - 1))
        p = p.union(frame)

    # zonas modulares laterales (fusible, borneras): grilla Ø3
    side_pts = []
    for sx in (1, -1):
        for sy in (1, -1):
            side_pts += [(sx * x, sy * y) for x, y in grid((30, 38, 46), (42, 50, 58, 66))]
    p = holes(p, side_pts, 3.0, -1, F0 + 2)

    # grilla M3 para los soportes de motor (van atornillados DEBAJO del piso, 4 esquinas)
    corner_pts = []
    for sx in (1, -1):
        for sy in (1, -1):
            corner_pts += [(sx * x, sy * y) for x, y in
                           grid((60, 68, 76), (34, 42, 50, 58, 66, 74, 82),
                                exclude=[(70, 50), (48, 80)], rmin=8)]
    p = holes(p, inside(corner_pts, T + 3.5), CLEAR, -1, F0 + 2)
    # pasacables de motores
    p = holes(p, WIRE_HOLES_0, 10.0, -1, F0 + 2)

    # pared trasera: llave on/off (19.2x13) + jack de carga Ø8
    p = p.cut(box(6, 19.2, 13.0, -L / 2, 45, 16))
    p = p.cut(cq.Workplane("YZ").circle(4.0).extrude(10).translate((-L / 2 - 2, -45, 22)))
    # pared delantera: 2 agujeros para el soporte IR
    for sy in (1, -1):
        p = p.cut(cq.Workplane("YZ").circle(CLEAR / 2).extrude(10).translate((XF - 6, sy * 32, 14)))
    # ventilación lateral (junto a los L298N)
    for sy in (1, -1):
        for x in (-15, -9, -3, 3, 9, 15):
            p = p.cut(cq.Workplane("XZ").slot2D(18, 3, angle=90).extrude(10, both=True).translate((x, sy * W / 2, 21)))
    return p

# ================================================================ PISO 1
def piso1():
    p = prism(WSQ, Z1, H1).cut(prism(off(WSQ, -T), Z1 + F1, H1))
    p = p.cut(groove(WSQ, Z1))                # recibe la lengüeta del piso 0
    p = p.union(ridge(WSQ, Z1 + H1))          # lengüeta para la carrocería

    # pasantes para tornillos al piso 0 (cabeza queda sobre el piso 1)
    p = holes(p, SCREW_01, CLEAR, Z1 - 1, F1 + 2)
    # columnas para la carrocería
    for x, y in SCREW_12:
        p = p.union(cyl(4.5, H1 - F1, x, y, Z1 + F1))
        p = p.cut(cyl(PILOT / 2, 14, x, y, Z1 + H1 - 14 + 0.01))

    zt = Z1 + F1

    def cradle(cx, cy, lx, ly, post=5.0, step=5.0):
        """cuna: 4 postes en esquinas con escalón de apoyo; la placa entra a presión/precinto"""
        posts = None
        for px, py in mirror4(lx / 2, ly / 2):
            b_ = box(post, post, step + 4, cx + px, cy + py, zt)
            posts = b_ if posts is None else posts.union(b_)
        return posts.cut(box(lx, ly, 10, cx, cy, zt + step))

    # ---- 2 placas de expansión ESP32 (giradas: 78 en Y), franja trasera
    ex, ey = ESPB[1] + 0.6, ESPB[0] + 0.6
    for sy in (1, -1):
        cy = sy * ESP_CY
        p = p.union(cradle(ESP_CX, cy, ex, ey))
        p = p.union(box(3, 50, 5, ESP_CX, cy, zt))                       # costilla central
        for dy in (-22, 22):                                             # precintos (lado delantero)
            p = p.cut(slot(6, 2.4, F1 + 2, ESP_CX + ex / 2 + 3.5, cy + dy, Z1 - 1, ang=90))
        # ventana USB en la pared lateral
        p = p.cut(cq.Workplane("XZ").rect(18, 20).extrude(10, both=True).edges("|Y").fillet(3)
                  .translate((ESP_CX, sy * W / 2, zt + 18)))

    # ---- placa de potencia 80 x 100 (sobre escalón de 5 mm)
    p = p.union(cradle(PB_C[0], PB_C[1], PB[0] + 0.6, PB[1] + 0.6, post=6.0))
    for dx in (-25, 25):
        for sy in (1, -1):
            p = p.cut(slot(6, 2.4, F1 + 2, PB_C[0] + dx, PB_C[1] + sy * (PB[1] / 2 + 3.8), Z1 - 1))
    p = p.union(box(3, 70, 5, PB_C[0], PB_C[1], zt))                      # costilla central

    # ---- XL4016 (marco bajo + precintos)
    fx, fy = XL16[0] + 0.6, XL16[1] + 0.6
    p = p.union(box(fx + 3, fy + 3, 1.2, XL16_C[0], XL16_C[1], zt).cut(box(fx, fy, 3, XL16_C[0], XL16_C[1], zt - 1)))
    for dx in (-20, 20):
        for sy in (1, -1):
            p = p.cut(slot(5, 2.2, F1 + 2, XL16_C[0] + dx, XL16_C[1] + sy * (fy / 2 + 2.5), Z1 - 1))

    # ---- zona A4988 (grilla Ø3) — frente izquierdo
    a_pts = [(A49_C[0] + dx, A49_C[1] + dy) for dx in (-8, 0, 8) for dy in (-8, 0, 8)]
    p = holes(p, inside(a_pts, T + 3), 3.0, Z1 - 1, F1 + 2)

    # ---- pasacables entre pisos
    p = p.cut(slot(30, 8, F1 + 2, ESP_CX, 0, Z1 - 1))                    # entre las dos ESP32
    p = p.cut(slot(24, 10, F1 + 2, 70, -40, Z1 - 1, ang=90))             # frente derecho
    p = p.cut(slot(18, 10, F1 + 2, 70, 8, Z1 - 1, ang=90))               # frente centro

    # ventilación lateral
    for sy in (1, -1):
        for x in (-10, 0, 10, 20, 30):
            p = p.cut(cq.Workplane("XZ").slot2D(18, 3, angle=90).extrude(10, both=True).translate((x, sy * W / 2, Z1 + 24)))

    # ---- TROMPA (parte baja): parrilla 3 franjas + faros + giros + paragolpes
    p = trompa_baja(p)
    return p

# ================================================================ CARROCERÍA (piso "3")
CAB_X0, CAB_X1, CAB_Y = -12.0, 44.0, 75.0
CAB_H = 56.0
HOOD_X1, HOOD_Y, HOOD_H = XF, 48.0, 30.0
FENDER_H = 22.0
BED_X1 = CAB_X0
EXP_HOLES = [(-80.0, 0.0), (-80.0, 38.0), (-80.0, -38.0)]   # anclajes para la expansión trasera

def carroceria(square=False):
    """square=True: frente en bloque (sin redondeos) para moldear a mano; mismo encastre con el piso 1"""
    WOUT = outline_wire(2.0) if square else WSQ
    z0 = Z2
    zt = z0 + PL2                                   # superficie de la caja
    p = prism(WOUT, z0, PL2)
    p = p.cut(groove(WSQ, z0))
    body = prism(WOUT, z0 - 1, 100)                  # para recortar todo al contorno

    # ---- CABINA (NEMA17 colgado del techo, eje hacia arriba)
    cab_cx = (CAB_X0 + CAB_X1) / 2
    cab = box(CAB_X1 - CAB_X0, 2 * CAB_Y, CAB_H, cab_cx, 0, zt).edges("|Z").fillet(10).faces(">Z").edges().fillet(8)
    inner = box(CAB_X1 - CAB_X0 - 2 * T, 2 * CAB_Y - 2 * T, CAB_H - 5 + 2, cab_cx, 0, zt - 2).edges("|Z").fillet(7).faces(">Z").edges().fillet(3)
    cab = cab.cut(inner)
    zw = zt + HOOD_H
    for sy in (1, -1):        # parabrisas partido
        cab = cab.cut(cq.Workplane("YZ").rect(54, 14).extrude(12).edges("|X").fillet(3)
                      .translate((CAB_X1 - 8, sy * 31, zw + 4 + 7)))
    for sy in (1, -1):        # ventanillas
        cab = cab.cut(cq.Workplane("XZ").rect(32, 18).extrude(12, both=True).edges("|Y").fillet(4)
                      .translate((cab_cx + 2, sy * CAB_Y, zt + 37)))
    cab = cab.cut(cq.Workplane("YZ").rect(80, 10).extrude(12).edges("|X").fillet(3)    # luneta
                  .translate((CAB_X0 - 6, 0, zt + 44)))
    ztop = zt + CAB_H         # montaje NEMA17 en techo
    cab = cab.cut(cyl(11.3, 12, cab_cx, 0, ztop - 8))
    for hx, hy in mirror4(NEMA_HOLE / 2, NEMA_HOLE / 2):
        cab = cab.cut(cyl(CLEAR / 2, 12, cab_cx + hx, hy, ztop - 8))
        cab = cab.cut(cyl(3.3, 3, cab_cx + hx, hy, ztop - 2.5))
    p = p.union(cab)
    p = p.cut(box(44, 100, PL2 + 2, cab_cx, 0, z0 - 1).edges("|Z").fillet(4))   # abertura NEMA/cables

    # ---- CAPÓ: plano atrás (SG90), nariz que cae en curva hasta la parrilla, coronado en sección
    x0 = CAB_X1 - 1
    zh = zt + HOOD_H
    if square:
        hood = box(HOOD_X1 - x0, 2 * HOOD_Y, HOOD_H, (x0 + HOOD_X1) / 2, 0, zt)
    else:
        prof = side_spline((x0, zh), [(NOSE_X0, zh), (79.5, zh - 4.5), (XF, zh - 15)],
                           [(XF, z0), (x0, z0)], tangents=[(1, 0), (0, -1)])
        cross = box(200, 2 * HOOD_Y, HOOD_H + PL2, 40, 0, z0).edges("|X and >Z").fillet(11)
        planv = box(HOOD_X1 - x0 + 10, 2 * HOOD_Y, 60, (x0 + HOOD_X1 + 10) / 2, 0, z0 - 1).edges("|Z and >X").fillet(5)
        planv = planv.intersect(box(HOOD_X1 - x0, 300, 70, (x0 + HOOD_X1) / 2, 0, z0 - 2))
        hood = prof.intersect(cross).intersect(planv)
    p = p.union(hood)
    # logo IME al frente del capó (sobre la parrilla)
    p = p.union(badge_at(LOGO_FRONT, (XF, 0, z0 + 9.5), right=(0, 1, 0), normal=(1, 0, 0)))

    # ---- GUARDABARROS: nacen bajos en la cabina, suben en arco y caen adelante (siguen en el piso 1)
    for sy in (1, -1):
        if square:
            fy0, fy1 = HOOD_Y - 0.5, W / 2
            fen = box(HOOD_X1 - x0, fy1 - fy0, FENDER_H, (x0 + HOOD_X1) / 2, sy * (fy0 + fy1) / 2, zt).intersect(body)
        else:
            prof = side_spline((x0, zt + 2), [(52, zt + 12), (63, zt + 19.5), (74, zt + 20.5), (XF + 3, zt + 9)],
                               [(XF + 3, z0), (x0, z0)], tangents=[(0.55, 1), (0.25, -1)])
            yc = sy * (FEN_Y0 - 1 + W / 2) / 2
            cross = box(200, W / 2 - FEN_Y0 + 1, FENDER_H + PL2 + 4, 40, yc, z0)
            cross = cross.edges("|X and >Z and " + (">Y" if sy > 0 else "<Y")).fillet(11)
            cross = cross.edges("|X and >Z and " + ("<Y" if sy > 0 else ">Y")).fillet(6)
            fen = prof.intersect(cross).intersect(fender_plan(z0, 60))
        p = p.union(fen)

    p = p.cut(groove(WSQ, z0))                      # re-abrir la ranura de encastre

    # ---- CAJA: bisagras fijas (puertas rebatibles aparte) + parantes delanteros con traba
    p = p.union(hinges_fixed())
    for sy in (1, -1):
        post = box(3.5, 4.0, AXZ + DH - zt, -14.25, sy * (W / 2 - DT - 0.4 - 2.0), zt - 0.01)
        p = p.union(post)
        p = p.cut(ycyl(PIN_FIX / 2, sy * (W / 2 - DT - 9), sy * (W / 2 - DT + 0.5), LATCH_FX, LATCH_Z))
    p = p.cut(hinge_pin_holes(PIN_FIX))
    for y in range(-77, 78, 11):    # tablones
        p = p.cut(box(BED_X1 - (-L / 2) - 8, 0.8, 0.6, (BED_X1 - L / 2) / 2, y, zt - 0.6))

    # anclajes de expansión: M3 pasante + tuerca hexagonal cautiva por debajo
    for x, y in EXP_HOLES:
        p = p.cut(cyl(CLEAR / 2, PL2 + 2, x, y, z0 - 1))
        p = p.cut(cq.Workplane("XY").polygon(6, 6.4).extrude(2.4).translate((x, y, z0 - 0.01)))

    # tornillos a piso 1 (avellanados)
    for x, y in SCREW_12:
        p = p.cut(cyl(CLEAR / 2, PL2 + 2, x, y, z0 - 1))
        p = p.cut(cq.Workplane("XY").circle(1.7).workplane(offset=1.8).circle(3.4).loft()
                  .translate((x, y, zt - 1.8 + 0.01)))
    return p

# ================================================================ PUERTAS REBATIBLES (caja)
ZT2 = Z2 + PL2                # superficie de la caja
DT, DH = 4.0, 26.0            # espesor y alto de puerta (desde el eje)
AXZ = ZT2 + 3.5               # altura del eje de bisagra
KR = 3.0                      # radio de nudillo
PIN_FIX, PIN_DOOR = 1.8, 2.1  # agujeros para perno de filamento 1.75 (fijo ajustado / puerta libre)
SX0, SX1 = -L / 2, BED_X1 - 0.4          # largo puerta lateral
SC = (SX0 + SX1) / 2
SIDE_D = [(SC - 22.8, SC - 8.8), (SC + 8.8, SC + 22.8)]       # nudillos de la puerta (simétricos)
SIDE_F = [(-81.4, SIDE_D[0][0] - 0.5), (SIDE_D[0][1] + 0.5, SIDE_D[1][0] - 0.5)]   # nudillos fijos
GY = W / 2 - DT - 0.4                    # semiancho puerta trasera
_seg = (2 * GY - 6 * 0.5) / 7
REAR_SEGS = [(-GY + i * (_seg + 0.5), -GY + i * (_seg + 0.5) + _seg) for i in range(7)]
REAR_F = REAR_SEGS[0::2]; REAR_D = REAR_SEGS[1::2]
LATCH_Z = AXZ + DH - 6
LATCH_RX = -L / 2 + DT / 2               # traba trasera (puerta lateral <-> trasera)
LATCH_FX = -14.25                        # traba delantera (puerta lateral <-> parante)
LOGO_FRONT = (11.0, 13.0)
LOGO_DOOR = (15.0, 18.0)

def xcyl(r, x0, x1, y, z):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def ycyl(r, y0, y1, x, z):
    a, b = min(y0, y1), max(y0, y1)
    return cq.Workplane("XZ").circle(r).extrude(b - a).translate((x, b, z))

def badge_at(size, center, right, normal):
    b = ime_badge(*size).val()
    pl = cq.Plane(origin=center, xDir=right, normal=normal)
    return cq.Workplane("XY").add(b.transformShape(pl.rG))

def hinges_fixed():
    out = None
    def add(o):
        nonlocal out
        out = o if out is None else out.union(o)
    for sy in (1, -1):
        ya = sy * (W / 2 - DT / 2)
        for a, b in SIDE_F:
            add(xcyl(KR, a, b, ya, AXZ))
            add(box(b - a, 2.4, AXZ - ZT2 + 0.01, (a + b) / 2, ya, ZT2 - 0.01))
    xa = -L / 2 + DT / 2
    for a, b in REAR_F:
        add(ycyl(KR, a, b, xa, AXZ))
        add(box(2.4, b - a, AXZ - ZT2 + 0.01, xa, (a + b) / 2, ZT2 - 0.01))
    return out

def hinge_pin_holes(d):
    h = None
    for sy in (1, -1):
        c = xcyl(d / 2, -L / 2 - 3, SIDE_D[1][1] + 1, sy * (W / 2 - DT / 2), AXZ)
        h = c if h is None else h.union(c)
    return h.union(ycyl(d / 2, -W / 2 - 3, W / 2 + 3, -L / 2 + DT / 2, AXZ))

def planks(face_cut, span, zs, skip):
    """ranuras horizontales (tablones); face_cut(a, b, z) devuelve el sólido a restar"""
    out = None
    for z in zs:
        for a, b in ((span[0] + 2, skip[0]), (skip[1], span[1] - 2)):
            if b - a > 2:
                c = face_cut(a, b, z)
                out = c if out is None else out.union(c)
    return out

def puerta_lateral():
    """puerta lateral IZQUIERDA (+Y) en posición de ensamble; la derecha es la misma pieza girada"""
    y_in, y_out = W / 2 - DT, W / 2
    yc = (y_in + y_out) / 2
    d = box(SX1 - SX0, DT, DH - 3.6, SC, yc, AXZ + 3.6)
    for a, b in SIDE_D:
        d = d.union(box(b - a, DT, 3.7, (a + b) / 2, yc, AXZ))
        d = d.union(xcyl(KR, a, b, yc, AXZ).intersect(box(b - a, 10, 10, (a + b) / 2, y_in + 5, AXZ - 5)))
    d = d.edges("|X and >Z").fillet(1.0)
    d = d.cut(planks(lambda a, b, z: box(b - a, 1.2, 0.9, (a + b) / 2, y_out, z),
                     (SX0, SX1), [AXZ + 9.5, AXZ + 15.5, AXZ + 21.5], (SC - 10, SC + 10)))
    d = d.union(badge_at(LOGO_DOOR, (SC, y_out, AXZ + 14.8), right=(-1, 0, 0), normal=(0, 1, 0)))
    d = d.cut(xcyl(PIN_DOOR / 2, SX0 - 1, SX1 + 1, yc, AXZ))
    for x in (LATCH_RX, LATCH_FX):
        d = d.cut(ycyl(PIN_DOOR / 2, y_in - 1, y_out + 2, x, LATCH_Z))
    return d

def puerta_lateral_der():
    return puerta_lateral().rotate((SC, 0, 0), (SC, 0, 1), 180)

def puerta_trasera():
    x_out, x_in = -L / 2, -L / 2 + DT
    xc = (x_out + x_in) / 2
    d = box(DT, 2 * GY, DH - 3.6, xc, 0, AXZ + 3.6)
    for a, b in REAR_D:
        d = d.union(box(DT, b - a, 3.7, xc, (a + b) / 2, AXZ))
        d = d.union(ycyl(KR, a, b, xc, AXZ).intersect(box(10, b - a, 10, x_in - 5, (a + b) / 2, AXZ - 5)))
    d = d.edges("|Y and >Z").fillet(1.0)
    d = d.cut(planks(lambda a, b, z: box(1.2, b - a, 0.9, x_out, (a + b) / 2, z),
                     (-GY, GY), [AXZ + 9.5, AXZ + 15.5, AXZ + 21.5], (-10, 10)))
    d = d.union(badge_at(LOGO_DOOR, (x_out, 0, AXZ + 14.8), right=(0, -1, 0), normal=(-1, 0, 0)))
    d = d.cut(ycyl(PIN_DOOR / 2, -GY - 1, GY + 1, xc, AXZ))
    for sy in (1, -1):    # trabas: perno que entra desde la puerta lateral
        d = d.cut(ycyl(PIN_FIX / 2, sy * GY, sy * (GY - 10), LATCH_RX, LATCH_Z))
    return d

# ================================================================ FRENTE BAJO: IR + SG90 + HC-SR04 (al piso 0)
SHAFT_X = 113.0               # eje del SG90 (vertical)
SERVO_ZB = -17.5              # fondo del cuerpo del SG90
HORN_Z = SERVO_ZB + 28.5      # cara superior del horn
SG_BODY_CX = SHAFT_X + 6.0 - SG_BODY[0] / 2

def frente_ir_hc():
    """se atornilla con 2 M3 a los agujeros del frente del piso 0 (y = ±32, z = 14), ranuras ±7 mm"""
    plate = box(4, 84, 49.5, XF + 2, 0, -25).cut(box(6, 32, 25, XF + 2, 0, 8))
    for s_ in (1, -1):
        plate = plate.cut(cq.Workplane("YZ").slot2D(18, CLEAR, angle=90).extrude(8).translate((XF - 2, s_ * 32, 14)))
    shelf = box(30, 100, 3, XF + 15, 0, -25)
    for s_ in (1, -1):
        shelf = shelf.cut(slot(20, CLEAR, 5, XF + 18, s_ * 37, -26, ang=90))
    p = plate.union(shelf)
    g = cq.Workplane("XZ").polyline([(XF + 3, -22), (XF + 22, -22), (XF + 3, 5)]).close().extrude(2.5, both=True)
    for y in (-20, 20):
        p = p.union(g.translate((0, y, 0)))
    # plataforma del SG90 (apoya en las solapas) + 2 costillas
    pt = SERVO_ZB + 15.9
    plat = box(126 - (XF + 4), 20, 2.5, (126 + XF + 4) / 2, 0, pt - 2.5)
    plat = plat.cut(box(SG_BODY[0] + 0.5, SG_BODY[1] + 0.5, 6, SG_BODY_CX, 0, pt - 4))
    for s_ in (1, -1):
        plat = plat.cut(cyl(0.9, 6, SG_BODY_CX + s_ * SG_TAB_HOLE / 2, 0, pt - 4))
    p = p.union(plat)
    for s_ in (1, -1):
        p = p.union(box(114 - (XF + 4), 2, (pt - 2.5) - (-22), (114 + XF + 4) / 2, s_ * 10, -22))
    return p

def soporte_hcsr04():
    """va sobre el horn del SG90; montar el HC con los pines HACIA ARRIBA"""
    d = cyl(12, 3)
    d = d.cut(cyl(1.2, 5, 0, 0, -1))
    for a in range(0, 360, 45):
        d = d.cut(cyl(0.8, 5, 7 * math.cos(math.radians(a)), 7 * math.sin(math.radians(a)), -1))
    plate = box(2.5, 48, 22, 5.25, 0, 3)
    for s_ in (1, -1):
        plate = plate.cut(cq.Workplane("YZ").circle(8.3).extrude(5).translate((3, s_ * HC_SPACING / 2, 14)))
        plate = plate.union(cq.Workplane("XZ").polyline([(0, 0), (4, 0), (4, 14)]).close().extrude(2)
                            .translate((0, s_ * 23 + 1, 3)))
    return d.union(box(10, 48, 3, 0, 0, 0)).union(plate)

def soporte_hc_ensamblado():
    return soporte_hcsr04().translate((SHAFT_X, 0, HORN_Z))

# ================================================================ ACCESORIOS (soporte IR viejo, reemplazado por frente_ir_hc)
def soporte_ir():
    # coordenadas locales: placa vertical contra el frente del piso 0 (X=0 cara de apoyo)
    plate = box(3, 84, 50, 1.5, 0, 0)
    for s in (1, -1):
        plate = plate.cut(cq.Workplane("YZ").slot2D(18, CLEAR, angle=90).extrude(6).translate((-1, s * 32, 39)))
    shelf = box(30, 100, 3, 15, 0, 0)
    for s in (1, -1):
        shelf = shelf.cut(slot(20, CLEAR, 5, 18, s * 37, -1, ang=90))
    shelf = shelf.cut(slot(30, CLEAR, 5, 18, 0, -1, ang=90))
    g = cq.Workplane("XZ").polyline([(3, 3), (22, 3), (3, 30)]).close().extrude(2.5, both=True)
    p = plate.union(shelf)
    for y in (-20, 20):
        p = p.union(g.translate((0, y, 0)))
    return p

# posición de montaje del soporte IR en el ensamble (regulable ±10 mm en altura)
def soporte_ir_ensamblado():
    return soporte_ir().translate((XF, 0, 14 - 39))

if __name__ == "__main__":
    import sys
    parts = {
        "P0_piso0_potencia": piso0,
        "P1_piso1_logica": piso1,
        "P2_carroceria": carroceria,
        "A1_soporte_hcsr04": soporte_hcsr04,
        "A2_frente_ir_hc": frente_ir_hc,
        "D1_puerta_lateral": puerta_lateral,
        "D2_puerta_trasera": puerta_trasera,
    }
    for n, f in parts.items():
        s = f()
        bb = s.val().BoundingBox()
        print(n, round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1), "vol", round(s.val().Volume() / 1000, 1), "cm3",
              "valid", s.val().isValid())
