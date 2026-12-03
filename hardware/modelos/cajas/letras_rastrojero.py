"""Letras estilo emblema 'Rastrojero Diesel' (años 70): verticales gruesas, horizontales finas, letras
cuadradas y apretadas unidas por una línea de base fina, entrada a la izquierda de la mayúscula
y cola a la altura de las minúsculas al final. Unidades: altura de minúscula = 1."""
from shapely import affinity
from shapely.geometry import Polygon, box as b
from shapely.ops import unary_union

T = 0.28       # trazo grueso (verticales)
H = 1.90       # altura de mayúscula
ASC = 1.37     # ascendentes (t, b)
GAP = 0.20     # separación entre letras
RND = 0.035    # redondeo de esquinas
BOWL = 0.63    # altura del cierre de la panza de la R


def _letras(t):
    return {
        "R": (1.00, [b(0, 0, T, H), b(0, H - t, 1.0, H), b(1.0 - T, BOWL, 1.0, H), b(-0.25, BOWL, 1.0, BOWL + t),
                     Polygon([(0.38, BOWL + t / 2), (0.38 + T, BOWL + t / 2), (0.82, 0), (0.82 - T, 0)])]),
        "a": (0.90, [b(0, 1 - t, 0.90, 1), b(0.90 - T, 0, 0.90, 1), b(0, 0, T, 0.55), b(0, 0.55 - t, 0.90, 0.55)]),
        "s": (0.80, [b(0, 1 - t, 0.80, 1), b(0, 0.5, T, 1), b(0, 0.5 - t / 2, 0.80, 0.5 + t / 2), b(0.80 - T, 0, 0.80, 0.5)]),
        "t": (0.65, [b(0.18, 0, 0.18 + T, ASC), b(0, 1 - t, 0.65, 1)]),
        "r": (0.75, [b(0, 0, T, 1), b(0, 1 - t, 0.75, 1), b(0.75 - T, 0.70, 0.75, 1)]),
        "o": (0.80, [b(0, 0, T, 1), b(0.80 - T, 0, 0.80, 1), b(0, 1 - t, 0.80, 1)]),
        "b": (0.80, [b(0, 0, T, ASC), b(0.80 - T, 0, 0.80, 1), b(0, 1 - t, 0.80, 1)]),
        "i": (T, [b(0, 0, T, 1)]),                       # sin punto, como la i de "Diesel"
    }


def palabra(txt, t=0.085, cola=0.9):
    """Contorno (shapely) de la palabra. t = espesor de las horizontales finas."""
    L = _letras(t)
    geoms, x = [], 0.0
    for ch in txt:
        w, parts = L[ch]
        geoms += [affinity.translate(p, x, 0) for p in parts]
        x += w + GAP
    x_end = x - GAP
    geoms.append(b(0, 0, x_end, t))                            # línea de base que une todo
    geoms.append(b(x_end - 0.2, 1 - t, x_end + cola, 1))       # cola arriba, como "Rastrojero"
    g = unary_union(geoms)
    return g.buffer(-RND, join_style=1).buffer(RND, join_style=1)
