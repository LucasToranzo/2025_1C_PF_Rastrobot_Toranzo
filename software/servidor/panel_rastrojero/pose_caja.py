# -*- coding: utf-8 -*-
"""
pose_caja.py  -  Cómo está apoyada la caja y cómo agarrarla
-------------------------------------------------------------
Trabaja con la calibración 2D de la cámara (homografía píxel → mm sobre la tarima,
4 o más puntos). Coordenadas del brazo: origen en el eje del NEMA, X hacia adelante,
Y hacia la izquierda (la tarima está en Y negativo), mm.

Idea (sin leer las letras):
  1. La mancha amarilla da el contorno de la caja en la imagen.
  2. Su borde de ABAJO es donde la caja apoya en la tarima: esos puntos SÍ están sobre
     el plano calibrado, así que se pasan a mm sin error de altura.
  3. Ese borde, en mm, es 1 segmento (caja de frente) o 2 (se ve una esquina: está girada).
     Su largo dice qué cara de la caja se ve; su ángulo, cuánto está girada.
  4. Con las medidas de la caja (largo, ancho, alto) se elige cómo está apoyada:
       acostada  (cara grande abajo)   → alto = el menor
       de costado                      → alto = el del medio
       parada                          → alto = el largo
     y se arma el rectángulo que ocupa sobre la tarima (huella).
  5. La pinza no tiene muñeca: cierra siempre de costado respecto del brazo. Para agarrar,
     el eje largo de la huella tiene que apuntar hacia el eje del NEMA. Se busca un punto
     sobre ese eje (y, si hace falta, cuánto mover el carro) que deje el desfase angular
     por debajo de la tolerancia y quede al alcance del brazo.

Las letras no hacen falta: la caja es simétrica para la pinza; lo que importa es la huella.
"""

import math

import numpy as np

try:
    import cv2
except ImportError:  # el panel avisa
    cv2 = None


# ------------------------------------------------------------ imagen → borde de abajo
def mascara_caja(frame, contorno):
    m = np.zeros(frame.shape[:2], np.uint8)
    cv2.drawContours(m, [contorno], -1, 255, -1)
    return m


def borde_inferior(mascara, margen_borde=3):
    """Para cada columna de la mancha, el píxel más bajo. Devuelve (pts Nx2, toca_izq, toca_der, cortada_arriba)."""
    h, w = mascara.shape
    cols = np.where(mascara.any(axis=0))[0]
    if len(cols) < 5:
        return None, False, False, False
    pts = []
    for u in cols:
        vs = np.flatnonzero(mascara[:, u])
        pts.append((float(u), float(vs.max())))
    pts = np.array(pts)
    toca_izq = cols.min() <= margen_borde
    toca_der = cols.max() >= w - 1 - margen_borde
    cortada_arriba = mascara[:margen_borde + 1, :].any()
    # columnas donde el borde de abajo toca el borde inferior de la imagen: no sirven
    pts = pts[pts[:, 1] < h - 1 - margen_borde]
    return pts, bool(toca_izq), bool(toca_der), bool(cortada_arriba)


def a_plano(H, pts_uv):
    p = cv2.perspectiveTransform(pts_uv.reshape(-1, 1, 2).astype(np.float64), np.asarray(H, np.float64))
    return p.reshape(-1, 2)


def a_imagen(Hinv, pts_xy):
    p = cv2.perspectiveTransform(np.asarray(pts_xy, np.float64).reshape(-1, 1, 2), np.asarray(Hinv, np.float64))
    return p.reshape(-1, 2)


def segmentos(pts_xy, tol_mm=4.0, min_mm=12.0):
    """Simplifica la polilínea del borde (en mm) y devuelve [(i0, i1)] índices de los tramos largos."""
    if len(pts_xy) < 3:
        return []
    ap = cv2.approxPolyDP(pts_xy.reshape(-1, 1, 2).astype(np.float32), tol_mm, False).reshape(-1, 2)
    # índices de los vértices simplificados en la polilínea original
    idx = [int(np.argmin(np.hypot(*(pts_xy - a).T))) for a in ap]
    tramos = []
    for i in range(len(idx) - 1):
        a, b = pts_xy[idx[i]], pts_xy[idx[i + 1]]
        if np.hypot(*(b - a)) >= min_mm:
            tramos.append((idx[i], idx[i + 1]))
    return tramos


def ajustar_recta(pts):
    """Recta por mínimos cuadrados (PCA) a un tramo: devuelve (punto inicial, punto final, dirección unitaria)."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c)
    d = vt[0]
    t = (pts - c) @ d
    a, b = c + d * t.min(), c + d * t.max()
    if (b - a) @ np.array([1.0, 0.0]) < 0:      # que vaya de X menor a X mayor (de atrás hacia adelante)
        a, b, d = b, a, -d
    return a, b, d


# ------------------------------------------------------------ cámara a partir de la homografía
def camara_desde_H(H, ancho, alto):
    """Recupera la cámara (foco, rotación, posición) desde la homografía píxel→mm de la tarima,
    suponiendo píxeles cuadrados y centro óptico en el medio de la imagen. Permite proyectar puntos
    con altura (la caja en 3D). Devuelve dict o None si no se puede."""
    G = np.linalg.inv(np.asarray(H, np.float64))          # mm (X, Y, 1) → píxel
    T = np.array([[1, 0, -ancho / 2.0], [0, 1, -alto / 2.0], [0, 0, 1]])
    G = T @ G
    g1, g2, g3 = G[:, 0], G[:, 1], G[:, 2]
    fs = []
    den = g1[2] * g2[2]
    if abs(den) > 1e-12:
        f2 = -(g1[0] * g2[0] + g1[1] * g2[1]) / den
        if f2 > 0:
            fs.append(f2)
    den = g2[2] ** 2 - g1[2] ** 2
    if abs(den) > 1e-12:
        f2 = (g1[0] ** 2 + g1[1] ** 2 - g2[0] ** 2 - g2[1] ** 2) / den
        if f2 > 0:
            fs.append(f2)
    if not fs:
        return None
    f = math.sqrt(float(np.median(fs)))
    if not (100 < f < 5000):
        return None
    Ki = np.diag([1 / f, 1 / f, 1.0])
    b1, b2, b3 = Ki @ g1, Ki @ g2, Ki @ g3
    lam = 2.0 / (np.linalg.norm(b1) + np.linalg.norm(b2))
    if (lam * b3)[2] < 0:                                  # la tarima tiene que quedar delante de la cámara
        lam = -lam
    r1, r2, t = lam * b1, lam * b2, lam * b3
    r3 = np.cross(r1, r2)
    R = np.column_stack([r1, r2, r3])
    K = np.array([[f, 0, ancho / 2.0], [0, f, alto / 2.0], [0, 0, 1]])
    cam = {"K": K, "R": R, "t": t, "f": f}
    # Z tiene que ser "hacia arriba": un punto alto se tiene que ver más arriba en la imagen
    p0, p1 = proyectar(cam, [[0, -250, 0], [0, -250, 50]])
    if p1[1] > p0[1]:
        R[:, 2] = -R[:, 2]
    cam["centro"] = (-R.T @ t).tolist()                   # posición de la cámara (mm)
    return cam


def proyectar(cam, P3):
    P3 = np.asarray(P3, np.float64)
    pc = (cam["R"] @ P3.T).T + cam["t"]
    uv = (cam["K"] @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


# ------------------------------------------------------------ hipótesis de apoyo
APOYOS = (
    ("acostada", (0, 1), 2),     # huella largo × ancho, alto = el menor
    ("de costado", (0, 2), 1),   # huella largo × menor, alto = ancho
    ("parada", (1, 2), 0),       # huella ancho × menor, alto = largo
)


def _costo_lado(medido, real, es_minimo):
    """Diferencia relativa. Si el tramo está cortado (es_minimo), solo penaliza si el medido es MAYOR."""
    if es_minimo:
        return max(0.0, medido - real) / real
    return abs(medido - real) / real


def estimar_pose(frame, contorno, H, dims, toca_tol=3, permitir_parada=False):
    """dims = (largo, ancho, alto_menor) de la caja en mm, ordenados de mayor a menor.
    Devuelve dict con la pose, o {"error": ...}."""
    dims = sorted([float(d) for d in dims], reverse=True)
    Hinv = np.linalg.inv(np.asarray(H, np.float64))
    mask = mascara_caja(frame, contorno)
    pts, toca_izq, toca_der, cortada = borde_inferior(mask, toca_tol)
    if pts is None or len(pts) < 8:
        return {"error": "no se ve el borde de abajo de la caja"}
    # 1) Sacar las partes casi verticales del borde (son aristas verticales de la caja, no están sobre la tarima)
    ap = cv2.approxPolyDP(pts.reshape(-1, 1, 2).astype(np.float32), 3.0, False).reshape(-1, 2)
    idx = [int(np.argmin(np.hypot(*(pts - q).T))) for q in ap]
    usar = np.ones(len(pts), bool)
    for i in range(len(idx) - 1):
        (u0, v0), (u1, v1) = pts[idx[i]], pts[idx[i + 1]]
        if abs(math.degrees(math.atan2(v1 - v0, (u1 - u0) or 1e-6))) > 55:
            usar[idx[i]:idx[i + 1] + 1] = False
    pts = pts[usar]
    if len(pts) < 8:
        return {"error": "no se encuentra el borde de abajo de la caja"}
    xy = a_plano(H, pts)
    lejos = np.hypot(*xy.T) < 2000                     # descartar lo que cae cerca del horizonte
    pts, xy = pts[lejos], xy[lejos]
    if len(pts) < 8:
        return {"error": "no se encuentra el borde de abajo de la caja"}

    # 2) Una recta (caja de frente) o dos (se ve una esquina), robusto a marcas y sombras
    def recta(seg):
        vx, vy, x0, y0 = cv2.fitLine(seg.astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        d = np.array([vx, vy], float)
        p0 = np.array([x0, y0], float)
        res = np.abs((seg - p0) @ np.array([-d[1], d[0]]))
        return d, p0, res

    def tramo(seg, uv):
        d, p0, res = recta(seg)
        ok = res < max(4.0, 2.5 * np.median(res))       # sin los puntos sueltos
        seg, uv = seg[ok], uv[ok]
        d, p0, res = recta(seg)
        t = (seg - p0) @ d
        ia, ib = int(np.argmin(t)), int(np.argmax(t))
        a, b = p0 + d * t[ia], p0 + d * t[ib]
        if (b - a)[0] < 0:                                # que vaya de X menor a X mayor
            a, b, d, ia, ib = b, a, -d, ib, ia
        return {"a": a, "b": b, "d": d, "largo": float(np.hypot(*(b - a))), "uv": (uv[ia], uv[ib]),
                "rms": float(np.sqrt(np.mean(res ** 2))), "n": len(seg)}

    una = tramo(xy, pts)
    rectas = [una]
    if una["rms"] > 2.0 and len(xy) >= 20:
        mejor = None
        for k in range(8, len(xy) - 8, max(1, len(xy) // 60)):
            r1, r2 = tramo(xy[:k], pts[:k]), tramo(xy[k:], pts[k:])
            if min(r1["largo"], r2["largo"]) < 12:
                continue
            ang = math.degrees(math.acos(min(1.0, abs(float(r1["d"] @ r2["d"])))))
            costo = r1["rms"] ** 2 * r1["n"] + r2["rms"] ** 2 * r2["n"]
            if ang > 45 and (mejor is None or costo < mejor[0]):
                mejor = (costo, r1, r2)
        if mejor is not None and mejor[0] < 0.5 * una["rms"] ** 2 * una["n"]:
            rectas = [mejor[1], mejor[2]]
    # ¿algún extremo llega al borde izquierdo/derecho de la imagen? entonces ese lado puede seguir afuera
    w_img = mask.shape[1]
    for r in rectas:
        r["trunc_a"] = r["trunc_b"] = False
        for clave, (u, _) in (("trunc_a", r["uv"][0]), ("trunc_b", r["uv"][1])):
            if u <= 10 or u >= w_img - 11:                 # el borde sigue fuera de la imagen
                r[clave] = True
        r["cortado"] = r["trunc_a"] or r["trunc_b"]

    # alto aproximado: en la cara de adelante, alto en píxeles × (mm por píxel del borde)
    r0 = max(rectas, key=lambda r: r["largo"])
    (ua, va), (ub, vb) = r0["uv"]
    u_lo, u_hi = int(min(ua, ub)), int(max(ua, ub))
    alturas = []
    for u in range(u_lo, u_hi + 1, max(1, (u_hi - u_lo) // 20 or 1)):
        vs = np.flatnonzero(mask[:, u])
        if len(vs):
            alturas.append(vs.max() - vs.min())
    px_largo = math.hypot(ub - ua, vb - va)
    alto_est = (float(np.median(alturas)) * r0["largo"] / px_largo) if alturas and px_largo > 1 else None

    cam = camara_desde_H(H, frame.shape[1], frame.shape[0])
    cam_xy = np.array(cam["centro"][:2]) if cam else np.array([0.0, 0.0])

    def normal_afuera(d, ref):
        """Normal al borde que se aleja de la cámara (la caja se extiende hacia atrás del borde que se ve)."""
        n = np.array([d[1], -d[0]])
        if cam:
            return n if (ref - cam_xy) @ n > 0 else -n
        return n if n[1] < 0 else -n

    def huella(lados, asg):
        if len(rectas) == 2:
            ra, rb = rectas
            cand = [(np.hypot(*(p - q)), p, q) for p in (ra["a"], ra["b"]) for q in (rb["a"], rb["b"])]
            _, pa, pb = min(cand, key=lambda t: t[0])
            K = (pa + pb) / 2
            da = (ra["b"] if np.allclose(pa, ra["a"]) else ra["a"]) - K
            db = (rb["b"] if np.allclose(pb, rb["a"]) else rb["a"]) - K
            da /= np.linalg.norm(da)
            db = db - (db @ da) * da
            db /= np.linalg.norm(db)
            la, lb = lados[asg[0]], lados[asg[1]]
            return np.array([K, K + da * la, K + da * la + db * lb, K + db * lb])
        r = rectas[0]
        l_borde, l_fondo = lados[asg[0]], lados[1 - asg[0]]
        d = r["d"]
        if r["trunc_a"] and not r["trunc_b"]:
            b = r["b"]
            a = b - d * l_borde
        elif r["trunc_b"] and not r["trunc_a"]:
            a = r["a"]
            b = a + d * l_borde
        else:
            m = (r["a"] + r["b"]) / 2
            a, b = m - d * l_borde / 2, m + d * l_borde / 2
        n = normal_afuera(d, (a + b) / 2)
        return np.array([a, b, b + n * l_fondo, a + n * l_fondo])

    def iou(esq, alto):
        """Qué tanto coincide la caja proyectada en 3D con la mancha amarilla."""
        P3 = [[x, y, 0.0] for x, y in esq] + [[x, y, alto] for x, y in esq]
        uv = proyectar(cam, P3).astype(np.float32)
        hull = cv2.convexHull(uv).astype(np.int32)
        m = np.zeros_like(mask)
        cv2.fillConvexPoly(m, hull, 255)
        inter = np.count_nonzero(m & mask)
        union = np.count_nonzero(m | mask)
        return inter / union if union else 0.0

    # elegir apoyo + qué lado de la huella es cada tramo
    mejor = None
    # 29/11: "parada" (sobre la cara más chica) casi nunca pasa y, cuando solo se ve un borde corto, el ajuste la
    # confunde con una caja acostada de punta. Se descarta salvo que se pida explícitamente.
    for nombre, (ia, ib), ih in APOYOS:
        if nombre == "parada" and not permitir_parada:
            continue
        lados = (dims[ia], dims[ib])
        alto = dims[ih]
        asignaciones = [(0, 1), (1, 0)] if len(rectas) == 2 else [(0,), (1,)]
        for asg in asignaciones:
            c = 0.0
            for r, k in zip(rectas, asg):
                c += _costo_lado(r["largo"], lados[k], r["cortado"])
            esq = huella(lados, asg)
            if cam:
                c = 0.35 * c + (1.0 - iou(esq, alto))          # manda la silueta 3D
            elif alto_est is not None:
                c += 0.6 * (max(0.0, alto_est - alto) / alto if cortada else abs(alto_est - alto) / alto)
            if mejor is None or c < mejor[0]:
                mejor = (c, nombre, lados, alto, asg, esq)
    costo, nombre, lados, alto, asg, esquinas = mejor
    esquinas = np.array(esquinas)
    centro = esquinas.mean(axis=0)
    s1 = esquinas[1] - esquinas[0]
    s2 = esquinas[3] - esquinas[0]
    if np.linalg.norm(s1) >= np.linalg.norm(s2):
        eje, l_largo, l_corto = s1 / np.linalg.norm(s1), float(np.linalg.norm(s1)), float(np.linalg.norm(s2))
    else:
        eje, l_largo, l_corto = s2 / np.linalg.norm(s2), float(np.linalg.norm(s2)), float(np.linalg.norm(s1))
    if eje[1] > 0:
        eje = -eje
    giro = math.degrees(math.atan2(eje[0], -eje[1]))  # 0° = eje largo perpendicular al carro (apunta a la tarima)
    return {
        "apoyo": nombre, "alto": alto, "alto_medido": None if alto_est is None else round(alto_est, 1),
        "huella": [round(l_largo, 1), round(l_corto, 1)], "centro": [round(float(centro[0]), 1), round(float(centro[1]), 1)],
        "eje": [float(eje[0]), float(eje[1])], "giro": round(giro, 1), "esquinas": esquinas.tolist(),
        "esquinas_px": a_imagen(Hinv, esquinas).tolist(), "tramos": len(rectas),
        "cortada": bool(cortada or any(r["cortado"] for r in rectas)), "confianza": round(max(0.0, 1.0 - costo), 2),
        # 29/11: cortada a los costados (el carro lo arregla moviéndose) vs. solo arriba (lejos del carro: una
        # caja larga perpendicular a la línea puede salirse por arriba; con el borde de abajo entero alcanza)
        "cortada_lado": bool(any(r["cortado"] for r in rectas)), "cortada_arriba": bool(cortada),
        "borde_px": [[list(map(float, r["uv"][0])), list(map(float, r["uv"][1]))] for r in rectas],
        "tramos_mm": [round(r["largo"], 1) for r in rectas],
    }


# ------------------------------------------------------------ agarre
def planear_agarre(pose, ik, aprox_dz, apertura_mm=140.0, tol_ang=90.0, margen_mm=15.0,
                   z_min=10.0, desplazamientos=None, vista=None, holgura_mm=6.0, largo_dedos=25.0, dz_agarre=0.0):
    """Decide si se puede agarrar y dónde.
    La pinza no tiene muñeca: cierra siempre de costado respecto del brazo (dirección tangente al giro
    de la base). No hace falta que la caja esté alineada: si con la pinza abierta la caja ENTERA entra
    entre los dedos, al cerrar la enderezan hasta apoyar en el lado más cercano.
    Lo que ocupa la caja en la dirección en que cierran los dedos es
        largo·|cos a| + ancho·|sin a|      (a = ángulo entre el eje largo y esa dirección)
    y como máximo es la diagonal de la huella. Si es menor que la apertura (menos una holgura), entra.
    Se agarra por el centro de la huella. Si hace falta, se prueba mover el carro
    (s mm hacia adelante: la caja queda s mm más atrás en X).
    vista = (Hinv, ancho_px, alto_px): solo se aceptan posiciones del carro en las que la caja sigue
    entera dentro de la imagen, para poder volver a medirla antes de agarrar.
    Devuelve el plan con menor |s|, o {"ok": False, "motivo": ...}."""
    if desplazamientos is None:
        desplazamientos = [0] + [s for k in range(10, 151, 10) for s in (k, -k)]
    C = np.array(pose["centro"], float)
    eje = np.array(pose["eje"], float)
    perp = np.array([-eje[1], eje[0]])
    l_largo, l_corto = pose["huella"]
    z = max(z_min, pose["alto"] / 2.0) + dz_agarre     # dz_agarre: ajuste fino de altura (- = más abajo)
    limite = apertura_mm - holgura_mm
    motivos = set()
    ocupa_min = None
    esq = np.array(pose["esquinas"], float)
    # 24/11: primero se busca agarrar por el CENTRO de la caja (moviendo el carro si hace falta); solo si en
    # ningún desplazamiento se puede, se acepta un punto corrido del centro (brazo más estirado, menos seguro).
    for solo_centro in (True, False):
      for s in desplazamientos:
          if vista is not None and s != 0:
              Hinv, wpx, hpx = vista
              uv = a_imagen(Hinv, esq - np.array([s, 0.0]))
              if (uv[:, 0].min() < 25 or uv[:, 0].max() > wpx - 26 or uv[:, 1].max() > hpx - 5):   # margen: la caja es alta
                  motivos.add("vista")
                  continue
          # puntos de agarre: el centro primero; si no llega, otros puntos dentro de la huella (más cerca del centro primero)
          cands = [np.zeros(2)]
          for t in np.linspace(-(l_largo / 2 - margen_mm), l_largo / 2 - margen_mm, 9):
              for q in np.linspace(-(l_corto / 2 - 8), l_corto / 2 - 8, 3) if l_corto > 16 else [0.0]:
                  if abs(t) > 1e-6 or abs(q) > 1e-6:
                      cands.append(eje * t + perp * q)
          cands.sort(key=lambda d: float(np.hypot(*d)))
          if solo_centro:
              cands = cands[:1]
          for dlt in cands:
              P = C + dlt - np.array([s, 0.0])
              radial = P / max(1e-6, np.linalg.norm(P))
              cierre = np.array([-radial[1], radial[0]])                  # dirección en la que cierran los dedos
              ce, cp = abs(float(eje @ cierre)), abs(float(perp @ cierre))
              ocupa = l_largo * ce + l_corto * cp
              ocupa_min = ocupa if ocupa_min is None else min(ocupa_min, ocupa)
              if ocupa > limite:
                  motivos.add("ancho")
                  continue
              if cp >= ce:                                             # los dedos la enderezan contra el lado corto
                  agarre, ancho, desfase = "por el ancho", l_corto, math.degrees(math.acos(min(1.0, cp)))
              else:
                  agarre, ancho, desfase = "por el largo", l_largo, math.degrees(math.acos(min(1.0, ce)))
                  if l_largo > limite:
                      motivos.add("ancho")
                      continue
              if desfase > tol_ang:
                  motivos.add("ang")
                  continue
              ok = True
              for pz in (z + aprox_dz, z):
                  _, err, _ = ik(float(P[0]), float(P[1]), float(pz))
                  if err:
                      ok = False
                      motivos.add("alcance")
                      break
              if not ok:
                  continue
              centrado = float(np.hypot(*dlt)) < 1
              return {"ok": True, "mover_carro_mm": s, "x": round(float(P[0]), 1), "y": round(float(P[1]), 1),
                      "z": round(z, 1), "desfase": round(desfase, 1), "agarre": agarre, "ancho_dedos": round(ancho, 1),
                      "ocupa_mm": round(ocupa, 1), "abre_mm": round(apertura_mm, 1), "centrado": centrado}
    if "alcance" in motivos:
        m = "la caja queda fuera del alcance del brazo"
    elif "ancho" in motivos:
        m = (f"la caja ocupa {ocupa_min:.0f} mm entre los dedos y la pinza abre {apertura_mm:.0f} mm "
             f"(con {holgura_mm:.0f} mm de holgura): al bajar los dedos chocarían con ella")
    elif "ang" in motivos:
        m = f"la caja está girada {abs(pose['giro']):.0f}°, más que la tolerancia ({tol_ang:.0f}°)"
    else:
        m = "para agarrarla habría que mover el carro tanto que la caja saldría de la imagen"
    return {"ok": False, "motivo": m}


def describir(pose, plan=None):
    if "error" in pose:
        return pose["error"]
    t = (f"{pose['apoyo']} · girada {pose['giro']:+.0f}° · huella {pose['huella'][0]:.0f}×{pose['huella'][1]:.0f} mm"
         f" · alto {pose['alto']:.0f} mm")
    if pose.get("cortada"):
        t += " · (parte fuera de la imagen)"
    if plan:
        if plan["ok"]:
            t += (f" → agarre {plan.get('agarre', '')} ({plan.get('ancho_dedos', 0):.0f} mm) "
                  f"{'por el centro' if plan.get('centrado', True) else 'corrido del centro'} en "
                  f"({plan['x']:.0f}, {plan['y']:.0f}, {plan['z']:.0f}) · torcida {plan['desfase']:.0f}° respecto de la pinza"
                  + (" (la endereza al cerrar)" if plan['desfase'] > 8 else "")
                  + f" · ocupa {plan.get('ocupa_mm', 0):.0f} de {plan.get('abre_mm', 0):.0f} mm"
                  + (f", mover carro {plan['mover_carro_mm']:+.0f} mm" if plan["mover_carro_mm"] else ""))
        else:
            t += f" → NO se puede agarrar: {plan['motivo']}"
    return t
