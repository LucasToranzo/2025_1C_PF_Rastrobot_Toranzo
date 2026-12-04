"""
vision_rastrojero.py - Visión del Rastrojero (cámara del celular -> coordenadas del brazo)

La cámara es el Moto G7 Play. Dos fuentes posibles (campo URL de la pestaña Visión):
  - "celular": el teléfono abre http://IP-DE-LA-PC:5000/cam en Chrome y manda los cuadros
    al server (POST /api/cam/frame). Sin app ni publicidades.
  - una URL MJPEG de una app tipo IP Webcam (por ejemplo http://192.168.1.55:8080/video).
Este módulo:
  - lee ese video en un hilo aparte (siempre se queda con el último cuadro)
  - lo reenvía al navegador en /video_feed, con la calibración dibujada encima
  - calibra píxel -> (X, Y) del brazo con puntos marcados en la tarima (el brazo da las coordenadas)
      >= 4 puntos: homografía del plano de la tarima
         3 puntos: afín
         2 puntos: solo X lineal con la columna del píxel (usar con "Y fija")
  - convierte un clic (o un objeto detectado por color) en el punto X, Y, Z para el brazo
  - lee códigos QR en el server (OpenCV) y, si está activado, le responde al robot cuando lo pide

La calibración se guarda en vision_calib.json, al lado del panel.
Necesita opencv-python y numpy:  pip install opencv-python numpy
"""
import json
import os
import threading
import time

try:
    import numpy as np
    import cv2
except ImportError:          # el panel funciona igual; la pestaña Visión avisa qué falta
    np = None
    cv2 = None

from flask import Response, jsonify, render_template, request

ARCHIVO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vision_calib.json")
FALTA_CV = "Falta instalar OpenCV: en una terminal, pip install opencv-python numpy"


# ============================================================
# CÁMARA
# ============================================================
class Camara:
    def __init__(self):
        self.url = ""
        self.lock = threading.Lock()
        self.frame = None
        self.t_frame = 0.0
        self.error = "sin configurar"
        self._gen = 0                       # cambia cada vez que se cambia la URL
        self._hilo = None
        self.ultimo_pedido = 0.0            # si nadie mira el video en 20 s, se deja de leer
        self.n_rx = 0                       # cuadros recibidos del celular (para medir fps)
        self.fps = 0.0
        self._t_fps = time.time()
        self.cliente = ""                   # IP del celular que manda cuadros

    def es_celular(self):
        return self.url.lower() == "celular"

    def configurar(self, url):
        with self.lock:
            self.url = (url or "").strip()
            self._gen += 1
            self.frame = None
            if self.es_celular():
                self.error = "esperando cuadros del celular (abrí http://IP-DE-LA-PC:5000/cam en Chrome)"
            else:
                self.error = "conectando..." if self.url else "sin configurar"
        self.asegurar()

    def recibir(self, datos, cliente=""):
        """Cuadro JPEG mandado por la página /cam del celular."""
        fr = cv2.imdecode(np.frombuffer(datos, np.uint8), cv2.IMREAD_COLOR)
        if fr is None:
            return False
        ahora = time.time()
        with self.lock:
            self.frame = fr
            self.t_frame = ahora
            self.error = ""
            self.cliente = cliente
            self.n_rx += 1
            dt = ahora - self._t_fps
            if dt >= 2:
                self.fps = round(self.n_rx / dt, 1)
                self.n_rx = 0
                self._t_fps = ahora
        return True

    def asegurar(self):
        self.ultimo_pedido = time.time()
        if cv2 is None or not self.url or self.es_celular():
            return
        if self._hilo is None or not self._hilo.is_alive():
            self._hilo = threading.Thread(target=self._loop, daemon=True)
            self._hilo.start()

    def _loop(self):
        cap, gen = None, None
        while True:
            if time.time() - self.ultimo_pedido > 20:      # nadie lo usa: soltar la cámara
                if cap is not None:
                    cap.release()
                self._hilo = None
                return
            with self.lock:
                url, g = self.url, self._gen
            if not url or url.lower() == "celular":         # pasó a modo celular: soltar la URL
                if cap is not None:
                    cap.release()
                self._hilo = None
                return
            if cap is None or gen != g:
                if cap is not None:
                    cap.release()
                cap = cv2.VideoCapture(url)
                try:
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                except Exception:
                    pass
                gen = g
                if not cap.isOpened():
                    with self.lock:
                        self.error = f"no se pudo abrir {url} (¿IP Webcam iniciado? ¿misma red WiFi?)"
                    cap.release()
                    cap = None
                    time.sleep(2)
                    continue
            ok, fr = cap.read()
            if not ok or fr is None:
                with self.lock:
                    self.error = "se cortó el video, reconectando..."
                cap.release()
                cap = None
                time.sleep(1)
                continue
            with self.lock:
                if gen == self._gen:
                    self.frame = fr
                    self.t_frame = time.time()
                    self.error = ""

    def ultimo(self):
        with self.lock:
            return (None if self.frame is None else self.frame.copy()), self.t_frame, self.error


CAM = Camara()


# ============================================================
# CALIBRACIÓN: píxel <-> (X, Y) en el plano de la tarima
# ============================================================
CAL = {
    "url": "http://192.168.1.50:8080/video",
    "puntos": [],          # [{"u":, "v":, "x":, "y":}]
    "y_fija": None,        # si no es None, la Y del objeto es siempre esta (tarima a distancia fija)
    "z_agarre": 20,        # Z con la que se agarra (sobre la tarima)
    "modelo": None,        # {"tipo": "homografia"|"afin"|"lineal_u", "M": [...]} + errores
    "color": None,         # HSV de referencia para detectar el objeto
    "caja_dims": [110, 50, 30],   # medidas de la caja (mm): largo, ancho, alto menor
    # 29/11: perfiles de caja (medidas + color). "caja_dims" y "color" son los de la caja activa; al guardar
    # se copian a su perfil. Las que no tienen color se lo toman con "Detectar por color" + clic sobre la caja.
    "cajas": {"amarilla": {"dims": [110, 50, 30], "color": [25, 171, 195]},
              "gotas": {"dims": [75, 35, 30], "color": None},
              "reliveran": {"dims": [105, 55, 20], "color": None},
              "power gold": {"dims": [140, 65, 35], "color": None}},
    "caja_activa": "amarilla",
    "apertura_mm": 140,    # cuánto abre la pinza entre los dedos (zona estriada, pinza abierta del todo)
    "tol_ang": 90,         # desfase máximo caja/pinza (90 = sin límite: decide si la caja entra entre los dedos)
    "largo_dedos": 25,     # largo de la parte de los dedos que toca la caja (mm)
    "dz_agarre": -20,      # ajuste de la altura de agarre de la caja (mm, - = más abajo)
    # 29/11: apertura de la pinza (mm, entre los centros de las zonas estriadas) según el ángulo del servo,
    # medida a mano. Con esto se cierra la pinza solo hasta el ancho de la caja menos "apriete_mm".
    "pinza_tabla": [[126, 110], [140, 88], [150, 65], [160, 43], [170, 18.5], [180, 1.5]],
    "apriete_mm": 5,       # cuánto menos que el ancho de la caja cierra la pinza (más = aprieta más)
    "tol_h": 7,            # tolerancia de color de la caja: tono (H, 0-179)
    "tol_s": 50,           # tolerancia de color de la caja: saturación
    "modo_linea": False,   # 3 puntos sobre una recta: X fija (el carro centra el objeto) e Y por fila
    "qr_auto": True,       # responder solo al robot cuando pide QR
    "qr_esperado": "",     # texto que tiene que tener el QR ("" = cualquier QR es posición correcta)
}
OBJ = {"u": None, "v": None, "x": None, "y": None}   # último punto apuntado (se dibuja)
_lock_cal = threading.Lock()


def cargar():
    if os.path.exists(ARCHIVO):
        try:
            with open(ARCHIVO, encoding="utf-8") as f:
                CAL.update(json.load(f))
        except Exception:
            pass
    CAM.configurar(CAL["url"])


def guardar():
    a = CAL.get("caja_activa")
    if a and a in (CAL.get("cajas") or {}):             # la caja activa guarda sus medidas y su color
        CAL["cajas"][a] = {"dims": list(CAL.get("caja_dims") or [110, 50, 30]), "color": CAL.get("color")}
    tmp = ARCHIVO + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(CAL, f, indent=2, ensure_ascii=False)
    os.replace(tmp, ARCHIVO)


def seleccionar_caja(nombre):
    """Activa un perfil de caja (medidas + color). Devuelve None o un texto de error."""
    nombre = (nombre or "").strip().lower()
    cajas = CAL.get("cajas") or {}
    if nombre not in cajas:
        return f"no hay una caja llamada '{nombre}' (cajas: {', '.join(cajas) or 'ninguna'})"
    with _lock_cal:
        CAL["caja_activa"] = nombre
        CAL["caja_dims"] = list(cajas[nombre]["dims"])
        CAL["color"] = cajas[nombre].get("color")
        guardar()
    if not CAL["color"]:
        return f"la caja '{nombre}' todavía no tiene color: elegila, poné Detectar por color y hacé clic sobre ella"
    return None


def ajustar(puntos):
    """Ajusta el modelo píxel -> mm. Devuelve (modelo, error)."""
    n = len(puntos)
    if np is None:
        return None, FALTA_CV
    uv = np.array([[p["u"], p["v"]] for p in puntos], dtype=np.float64)
    xy = np.array([[p["x"], p["y"]] for p in puntos], dtype=np.float64)
    if CAL.get("modo_linea"):
        if n < 3:
            return None, "Modo línea: hacen falta 3 puntos sobre la recta"
        v, y = uv[:, 1], xy[:, 1]
        if np.ptp(v) < 10:
            return None, "Los puntos están en la misma fila de la imagen"
        # y = (a·v + b) / (c·v + 1)  ->  a·v + b − c·v·y = y   (perspectiva en 1D)
        A = np.column_stack([v, np.ones(n), -v * y])
        (a, b, c), *_ = np.linalg.lstsq(A, y, rcond=None)
        modelo = {"tipo": "linea_v", "M": [float(a), float(b), float(c)],
                  "x_fija": float(xy[:, 0].mean()), "u0": float(uv[:, 0].mean()),
                  "u_fit": [float(t) for t in np.polyfit(v, uv[:, 0], 1)]}     # columna de la recta según la fila
    elif n >= 4:
        H, _ = cv2.findHomography(uv, xy, 0)
        if H is None:
            return None, "No se pudo calcular la homografía (¿puntos alineados?)"
        modelo = {"tipo": "homografia", "M": H.tolist()}
    elif n == 3:
        A = np.hstack([uv, np.ones((3, 1))])
        if abs(np.linalg.det(A)) < 1e-6:
            return None, "Los 3 puntos están alineados en la imagen"
        M = np.linalg.solve(A, xy).T            # 2x3
        modelo = {"tipo": "afin", "M": M.tolist()}
    elif n == 2:
        du = uv[1, 0] - uv[0, 0]
        if abs(du) < 5:
            return None, "Los 2 puntos están en la misma columna de la imagen"
        a = (xy[1, 0] - xy[0, 0]) / du
        c = xy[0, 0] - a * uv[0, 0]
        modelo = {"tipo": "lineal_u", "M": [a, c, float(xy[:, 1].mean())]}
    else:
        return None, "Hacen falta al menos 2 puntos (4 o más para medir también Y)"
    errs = []
    for p in puntos:
        x, y = pix_a_xy(modelo, p["u"], p["v"])
        errs.append(round(float(np.hypot(x - p["x"], y - p["y"])), 1))
    modelo["errores"] = errs
    modelo["error_max"] = max(errs) if errs else 0
    return modelo, None


def u_linea(modelo, v):
    """Columna de la recta calibrada a la altura de la fila v (la recta puede estar un poco inclinada)."""
    pu, qu = modelo.get("u_fit", [0.0, modelo["u0"]])
    return pu * v + qu


def pix_a_xy(modelo, u, v):
    t, M = modelo["tipo"], modelo["M"]
    if t == "linea_v":
        a, b, c = M
        return float(modelo["x_fija"]), float((a * v + b) / (c * v + 1.0))
    if t == "homografia":
        H = np.array(M)
        p = H @ np.array([u, v, 1.0])
        return float(p[0] / p[2]), float(p[1] / p[2])
    if t == "afin":
        M = np.array(M)
        p = M @ np.array([u, v, 1.0])
        return float(p[0]), float(p[1])
    a, c, ym = M
    return float(a * u + c), float(ym)


def xy_a_pix(modelo, x, y):
    t, M = modelo["tipo"], modelo["M"]
    if t == "linea_v":
        a, b, c = M
        v = (y - b) / (a - c * y)
        return float(u_linea(modelo, v)), float(v)
    if t == "homografia":
        Hi = np.linalg.inv(np.array(M))
        p = Hi @ np.array([x, y, 1.0])
        return float(p[0] / p[2]), float(p[1] / p[2])
    if t == "afin":
        A = np.vstack([np.array(M), [0, 0, 1]])
        p = np.linalg.inv(A) @ np.array([x, y, 1.0])
        return float(p[0]), float(p[1])
    return None


def apuntar(u, v):
    """Píxel -> punto del brazo (x, y, z). Usa Y fija si está configurada."""
    if not CAL.get("modelo"):
        return None, "Primero calibrá la cámara"
    x, y = pix_a_xy(CAL["modelo"], u, v)
    if CAL.get("y_fija") is not None:
        y = float(CAL["y_fija"])
    z = float(CAL.get("z_agarre", 20))
    OBJ.update(u=u, v=v, x=x, y=y)
    punto = {"x": round(x, 1), "y": round(y, 1), "z": round(z, 1)}
    if CAL["modelo"]["tipo"] == "linea_v":     # cuánto tiene que moverse el carro para centrar el objeto
        punto["desvio_px"] = round(u - u_linea(CAL["modelo"], v), 1)
    return punto, None


# ============================================================
# DETECCIÓN POR COLOR (objeto de color liso)
# ============================================================
def color_en(frame, u, v, r=4):
    h, w = frame.shape[:2]
    u, v = int(round(u)), int(round(v))
    roi = frame[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    return [int(x) for x in np.median(hsv, axis=0)]


def detectar_info(frame, hsv_ref):
    """Como detectar() pero devuelve más datos de la mancha más grande:
    u, v (centro), v_base (borde de abajo = donde la caja apoya en la tarima), área y caja (x, y, w, h)."""
    cs = _contornos(frame, hsv_ref)
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    m = cv2.moments(c)
    if m["m00"] == 0:
        return None
    x, y, w, h = cv2.boundingRect(c)
    return {"u": m["m10"] / m["m00"], "v": m["m01"] / m["m00"], "v_base": float(y + h),
            "area": float(cv2.contourArea(c)), "caja": [int(x), int(y), int(w), int(h)]}


def detectar(frame, hsv_ref, semilla=None):
    """Busca la mancha del color de referencia. Devuelve (u, v) del centro, o None."""
    cs = _contornos(frame, hsv_ref)
    if not cs:
        return None
    if semilla is not None:
        dentro = [c for c in cs if cv2.pointPolygonTest(c, (float(semilla[0]), float(semilla[1])), False) >= 0]
        c = max(dentro or cs, key=cv2.contourArea)
    else:
        c = max(cs, key=cv2.contourArea)
    m = cv2.moments(c)
    if m["m00"] == 0:
        return None
    return m["m10"] / m["m00"], m["m01"] / m["m00"]


_qr_det = {"d": None}


def _qr_centros(frame):
    """Centros (px) de los QR visibles en el cuadro y del último QR leído (si es reciente)."""
    out = []
    try:
        if _qr_det["d"] is None:
            _qr_det["d"] = cv2.QRCodeDetector()
        ok, pts = _qr_det["d"].detect(frame)
        if ok and pts is not None:
            p = pts.reshape(-1, 2)
            out.append((float(p[:, 0].mean()), float(p[:, 1].mean())))
    except Exception:
        pass
    if QR.get("pts") and time.time() - QR.get("t", 0) < 1.0:     # solo si es de recién: al avanzar el QR se corre
        p = np.array(QR["pts"], float).reshape(-1, 2)
        out.append((float(p[:, 0].mean()), float(p[:, 1].mean())))
    return out


def _contornos(frame, hsv_ref):
    h0, s0, v0 = hsv_ref
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # 24/11: tolerancia más chica (antes 12/70): con la anterior el cartón marrón (H~12, S~100) pasaba por la caja amarilla
    dh, ds = int(CAL.get("tol_h", 7)), int(CAL.get("tol_s", 50))
    # 28/11: la cara en sombra de la caja es MÁS saturada y mucho más oscura que la de arriba (medido: S 248, V 80
    # contra S 171, V 195 de referencia). Por eso: sin tope de saturación ni de brillo, y piso de brillo bajo.
    # El cartón y las sombras sobre el papel quedan afuera por el tono (H ~12-13) y la saturación (S ~60).
    # 01/12: el piso de saturación no pasa de 130: si el color se tomó en una cara muy saturada (S 255), las caras
    # iluminadas de la misma caja (S ~160) quedaban afuera. El cartón (S ~100) sigue quedando afuera.
    smin, smax = max(70, min(s0 - ds, 130)), 255
    vmin, vmax = max(40, v0 - 150), 255
    if s0 < 60:
        # 29/11: caja BLANCA (color de referencia casi sin saturación). El tono no sirve: se toma todo lo poco
        # saturado y no oscuro. La cara en sombra queda gris (V ~50-110), así que hace falta FONDO OSCURO
        # debajo (V < 40); las letras de color (S alta) quedan como huecos que se cierran solos.
        # 01/12 13:45: el modo blanco era demasiado permisivo (todo lo poco saturado y no oscuro): la tela negra de
        # fondo, que con el brillo de la cámara sale gris (V 50-100), entraba como "caja blanca" y se pegaba a la
        # hoja del QR. Ahora la mancha nace de lo BLANCO de verdad (brillante y sin color) y solo se le suma lo gris
        # que esté pegado (cara en sombra de la misma caja, a menos de ~10 px).
        vb = max(140, v0 - 100)
        semilla = cv2.inRange(hsv, np.array([0, 0, vb]), np.array([179, 55, 255]))
        suelto = cv2.inRange(hsv, np.array([0, 0, 40]), np.array([179, 110, 255]))
        k = np.ones((5, 5), np.uint8)
        semilla = cv2.morphologyEx(semilla, cv2.MORPH_OPEN, k)
        halo = cv2.dilate(semilla, np.ones((21, 21), np.uint8))
        m = semilla | (suelto & halo)
        m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cs = [c for c in cs if cv2.contourArea(c) > 150]
        # 01/12: una mancha con muchos huecos oscuros (hoja con QR / texto) no es una cara lisa de caja
        def _llena(c):
            mk = np.zeros(m.shape, np.uint8)
            cv2.drawContours(mk, [c], -1, 255, -1)
            ar = cv2.countNonZero(mk)
            return ar > 0 and cv2.countNonZero(m & mk) / ar >= 0.8
        cs = [c for c in cs if _llena(c)]
        # 01/12: un objeto gris oscuro (V ~55, S ~70) entraba como caja blanca. Se exige que la mancha tenga
        # una parte BLANCA de verdad (brillante y sin color); la cara en sombra se acepta si está pegada a ella.
        alto = cv2.inRange(hsv, np.array([0, 0, max(150, v0 - 70)]), np.array([179, 50, 255]))
        def _tiene_blanco(c):
            mk = np.zeros(alto.shape, np.uint8)
            cv2.drawContours(mk, [c], -1, 255, -1)
            n = cv2.countNonZero(alto & mk)
            return n >= max(150, 0.25 * cv2.contourArea(c))
        cs = [c for c in cs if _tiene_blanco(c)]
        # 01/12 13:50: la hoja del QR está siempre en la zona cercana al carro. Una caja a agarrar tiene su borde
        # lejano bien más allá (Y < -235 mm sobre la mesa): toda mancha blanca que quede entera en la zona cercana
        # se descarta (aunque el QR esté cortado y no se pueda leer).
        modelo = CAL.get("modelo")
        if modelo and modelo.get("tipo") == "homografia":
            ymax = -float(CAL.get("blanco_y_cerca", 235))

            def _lejos(c):
                u, v = c.reshape(-1, 2)[c.reshape(-1, 2)[:, 1].argmin()]
                return pix_a_xy(modelo, float(u), float(v))[1] < ymax
            cs = [c for c in cs if _lejos(c)]
        # 01/12: la hoja blanca del QR de la tarima pasaba como caja blanca: se descarta toda mancha que
        # tenga adentro un QR (el que se ve en este cuadro o el último leído hace menos de 1 s).
        qrs = _qr_centros(frame)
        if qrs:
            cs = [c for c in cs if not any(cv2.pointPolygonTest(c, q, False) >= 0 for q in qrs)]
        return cs
    if h0 - dh < 0:                 # el rojo da la vuelta en H (0..179)
        rangos = [(0, h0 + dh), (180 + h0 - dh, 179)]
    elif h0 + dh > 179:
        rangos = [(h0 - dh, 179), (0, h0 + dh - 180)]
    else:
        rangos = [(h0 - dh, h0 + dh)]
    mask = None
    for a, b in rangos:
        m = cv2.inRange(hsv, np.array([a, smin, vmin]), np.array([b, smax, vmax]))
        mask = m if mask is None else (mask | m)
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    # 01/12: unir caras de la misma caja separadas por una franja de otro color (bordes, aristas, guardas):
    # cierre grande, para que la cara larga de una caja girada no quede como otra mancha.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in cs if cv2.contourArea(c) > 150]


# ============================================================
# QR (lo lee el server sobre el último cuadro)
# ============================================================
QR = {"texto": None, "t": 0.0, "pts": None}       # último QR leído
PEDIDO = {"hasta": 0.0}                            # el robot está esperando un QR hasta este momento
FOCO = {"pedido": False, "estado": "", "rango": None, "cmd": None, "cmd_nuevo": False, "barriendo": False}
# enfoque del celular: pedido del panel, último estado informado, rango de distancias que acepta la cámara y
# distancia que el server le pide (barrido automático: prueba varias, mide la nitidez y deja la mejor)


def nitidez(frame):
    """Varianza del laplaciano en el centro de la imagen (más = más nítido)."""
    if frame is None:
        return 0.0
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    g = g[h // 6: h - h // 6, w // 6: w - w // 6]
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def _ev(origen, texto):
    f = _qr.get("evento") if "_qr" in globals() else None
    if f:
        f(origen, texto)


def _pedir_foco(d):
    FOCO["cmd"], FOCO["cmd_nuevo"] = round(float(d), 4), True


def enfocar(bloquear=False, n=12, dmax_tope=10.0, timeout_s=40.0):
    """Arranca el barrido de enfoque (si el celular informa el rango). Con bloquear=True espera a que termine.
    Devuelve False si el celular no deja controlar el enfoque."""
    if not (FOCO["rango"] and CAM.es_celular()):
        return False
    if not FOCO["barriendo"]:
        FOCO["barriendo"] = True
        threading.Thread(target=_barrido_foco, args=(n, dmax_tope), daemon=True).start()
    if bloquear:
        fin = time.time() + timeout_s
        while FOCO["barriendo"] and time.time() < fin:
            time.sleep(0.2)
    return True


def _barrido_foco(n=12, dmax_tope=10.0):
    """Prueba n distancias de enfoque (repartidas en dioptrías), mide la nitidez y fija la mejor."""
    try:
        dmin, dmax = FOCO["rango"]
        dmin = max(dmin, 0.01)
        dmax = min(max(dmax, dmin * 1.01), 10.0, max(dmax_tope, dmin * 1.01))
        cands = sorted({round(1.0 / x, 4) for x in np.linspace(1.0 / dmax, 1.0 / dmin, n)})
        _ev("panel", f"Cámara: buscando el mejor enfoque ({len(cands)} distancias entre {dmin:.2f} y {dmax:.2f} m)")
        res = []
        for d in cands:
            _pedir_foco(d)
            time.sleep(0.9)                                   # que el celular aplique y lleguen cuadros nuevos
            vals = []
            for _ in range(3):
                fr, _, _ = CAM.ultimo()
                vals.append(nitidez(fr))
                time.sleep(0.15)
            res.append((float(np.median(vals)), d))
        mejor = max(res)[1]
        _pedir_foco(mejor)
        _ev("panel", f"Cámara: enfoque fijado en {mejor:.2f} m (el más nítido)")
    except Exception as e:
        _ev("panel", f"Cámara: falló el barrido de enfoque: {e}")
    finally:
        FOCO["barriendo"] = False
_qr = {"hilo": None, "evento": None, "publicar": None, "t_ultimo_cuadro": 0.0, "ultimo_txt": None, "t_txt": 0.0}


def _decodificar_qr(det, fr):
    """01/12: el cuadro crudo a veces no decodifica (QR en el borde, algo inclinado o con poca luz) aunque se ve
    bien: se reintenta binarizado (Otsu) y con umbral adaptativo. Devuelve (texto, puntos)."""
    try:
        txt, pts, _ = det.detectAndDecode(fr)
        if txt:
            return txt, pts
        g = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)
        _, th = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        txt, pts, _ = det.detectAndDecode(th)
        if txt:
            return txt, pts
        ad = cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 5)
        txt, pts, _ = det.detectAndDecode(ad)
        if txt:
            return txt, pts
    except Exception:
        pass
    return "", None


def _qr_loop():
    det = cv2.QRCodeDetector()
    while True:
        time.sleep(0.25)
        fr, t, _ = CAM.ultimo()
        if fr is None or t == _qr["t_ultimo_cuadro"] or time.time() - t > 3:
            if PEDIDO["hasta"] and time.time() > PEDIDO["hasta"]:
                PEDIDO["hasta"] = 0.0
                _qr["evento"]("panel", "QR: el robot lo pidió pero no se leyó ninguno a tiempo")
            continue
        _qr["t_ultimo_cuadro"] = t
        txt, pts = _decodificar_qr(det, fr)
        ahora = time.time()
        if txt:
            QR.update(texto=txt, t=ahora, pts=None if pts is None else pts.reshape(-1, 2).tolist())
            if txt != _qr["ultimo_txt"] or ahora - _qr["t_txt"] > 10:     # no llenar Eventos
                _qr["evento"]("panel", f"QR leído por la cámara: {txt}")
            _qr["ultimo_txt"], _qr["t_txt"] = txt, ahora
            if PEDIDO["hasta"] and ahora <= PEDIDO["hasta"]:
                PEDIDO["hasta"] = 0.0
                esp = (CAL.get("qr_esperado") or "").strip()
                res = "posicion_correcta" if (not esp or txt.strip() == esp) else "posicion_incorrecta"
                ok = _qr["publicar"](res, txt) if _qr["publicar"] else False
                _qr["evento"]("panel", f"QR -> robot: {res} (leído '{txt}'" + (f", esperado '{esp}'" if esp else "")
                              + (")" if ok else ") NO ENVIADO"))
        elif PEDIDO["hasta"] and ahora > PEDIDO["hasta"]:
            PEDIDO["hasta"] = 0.0
            _qr["evento"]("panel", "QR: el robot lo pidió pero no se leyó ninguno a tiempo")


def pedido_qr(timeout_ms=8000):
    """Lo llama el panel cuando el robot publica robot/qr_solicitud."""
    if not CAL.get("qr_auto"):
        return False
    seg = (timeout_ms / 1000.0) if timeout_ms and timeout_ms > 0 else 30.0
    PEDIDO["hasta"] = time.time() + seg
    return True


# ============================================================
# POSE DE LA CAJA (calibración 2D)  -> pose_caja.py
# ============================================================
POSE = {"pose": None, "plan": None, "t": 0.0}
_ext = {"ik": None, "valores": None}


def es_2d():
    m = CAL.get("modelo")
    return bool(m) and m["tipo"] == "homografia"


def _lado_corto_mm(c):
    """Lado corto del rectángulo mínimo de la mancha, pasada a mm sobre la mesa con la calibración."""
    try:
        pts = c.reshape(-1, 2).astype(float)
        xy = np.array([pix_a_xy(CAL["modelo"], u, v) for u, v in pts], np.float32)
        (_, _), (w, h), _ = cv2.minAreaRect(xy)
        return float(min(w, h))
    except Exception:
        return 1e9


_DET = {"n": 0}


def _guardar_jpg(ruta, img):
    """cv2.imwrite falla en silencio con rutas con tildes o °; esto no."""
    try:
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            with open(ruta, "wb") as f:
                f.write(buf.tobytes())
    except Exception:
        pass


def _guardar_deteccion(frame, cs, pose, conf):
    """Guarda lo que vio la detección en la carpeta 'detecciones' (últimas 20): manchas en gris, la elegida en
    magenta y el texto con la confianza. Sirve para revisar después qué tomó como caja."""
    try:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "detecciones")
        os.makedirs(base, exist_ok=True)
        im = frame.copy()
        for c in cs:
            cv2.drawContours(im, [c], -1, (180, 180, 180), 2)
        if pose:
            cv2.polylines(im, [np.array(pose["esquinas_px"], np.int32).reshape(-1, 1, 2)], True, (255, 0, 255), 2)
        cv2.putText(im, f"conf {conf:.2f}  manchas {len(cs)}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        _DET["n"] += 1
        nombre = f"det_{time.strftime('%H%M%S')}_{_DET['n']:03d}"
        _guardar_jpg(os.path.join(base, nombre + ".jpg"), im)
        _guardar_jpg(os.path.join(base, nombre + "_crudo.jpg"), frame)
        viejos = sorted(f for f in os.listdir(base) if f.endswith(".jpg"))
        for f in viejos[:-40]:
            os.remove(os.path.join(base, f))
    except Exception:
        pass


def analizar_caja(frame):
    """Pose de la caja + plan de agarre. Devuelve (pose, plan, error)."""
    import pose_caja
    if not es_2d():
        return None, None, "la pose de la caja necesita la calibración 2D (4 o más puntos, sin Modo línea)"
    if not CAL.get("color"):
        return None, None, "falta el color de la caja (Detectar por color y clic sobre la caja)"
    cs = _contornos(frame, CAL["color"])
    # 01/12: un reflejo de luz en un borde (franja fina) pasaba como caja: se descartan manchas cuyo lado
    # corto, medido en mm sobre la mesa, sea menos de la mitad de la medida más chica de la caja
    # (01/12, 13:20: apagado por defecto: el filtro de confianza de abajo ya descarta esas manchas, y este podía
    # rechazar una caja real vista de a pedazos. Se prende con CAL["lado_min_factor"] > 0.)
    dims = CAL.get("caja_dims", [110, 50, 30])
    fac = float(CAL.get("lado_min_factor", 0.0))
    if fac > 0:
        minimo = fac * min(dims)
        cs = [c for c in cs if _lado_corto_mm(c) >= minimo]
    if not cs:
        _guardar_deteccion(frame, [], None, -1.0)
        return None, None, "no se ve la caja"
    # 01/12: se prueba cada mancha (las 4 más grandes) y se queda con la que mejor coincide con la silueta 3D de la
    # caja esperada. Si ninguna llega a "conf_min", lo que se ve NO es la caja (reflejos, objetos, la hoja del QR...)
    conf_min = float(CAL.get("conf_min", 0.0))      # 0 = apagado (01/12 13:45: rechazaba cajas reales de colores que la máscara cubre a medias)
    mejor, mejor_err, mejor_conf = None, None, -1.0
    for c in sorted(cs, key=cv2.contourArea, reverse=True)[:4]:
        pz = pose_caja.estimar_pose(frame, c, CAL["modelo"]["M"], dims,
                                    permitir_parada=bool(CAL.get("permitir_parada", False)))
        if "error" in pz:
            mejor_err = mejor_err or pz["error"]
            continue
        if pz["confianza"] > mejor_conf:
            mejor, mejor_conf = pz, pz["confianza"]
    _guardar_deteccion(frame, cs, mejor, mejor_conf)
    if mejor is None:
        POSE.update(pose=None, plan=None, t=time.time())
        return None, None, mejor_err or "no se ve la caja"
    if conf_min > 0 and mejor_conf < conf_min:
        POSE.update(pose=None, plan=None, t=time.time())
        return None, None, f"lo que se ve no parece la caja (coincide {mejor_conf:.2f} con su silueta, mínimo {conf_min:.2f})"
    pose = mejor
    vals = _ext["valores"]() if _ext["valores"] else {}
    Hinv = np.linalg.inv(np.array(CAL["modelo"]["M"], float))
    plan = pose_caja.planear_agarre(pose, _ext["ik"], vals.get("br_aprox_dz", 40),
                                    apertura_mm=float(CAL.get("apertura_mm", 140)), tol_ang=float(CAL.get("tol_ang", 90)),
                                    largo_dedos=float(CAL.get("largo_dedos", 25)),
                                    dz_agarre=float(CAL.get("dz_agarre", -20)),
                                    vista=(Hinv, frame.shape[1], frame.shape[0]))
    if plan.get("ok"):
        plan["grip"] = grip_para_ancho(plan["ancho_dedos"])
    POSE.update(pose=pose, plan=plan, t=time.time())
    return pose, plan, None


def grip_para_ancho(ancho_mm):
    """Ángulo del servo de la pinza para que quede abierta (ancho - apriete) mm, interpolando la tabla medida."""
    tabla = sorted(CAL.get("pinza_tabla") or [[126, 110], [180, 0]])
    objetivo = max(0.0, float(ancho_mm) - float(CAL.get("apriete_mm", 5)))
    if objetivo >= tabla[0][1]:
        return float(tabla[0][0])
    for (a0, o0), (a1, o1) in zip(tabla, tabla[1:]):
        if o1 <= objetivo <= o0:
            return round(a0 + (o0 - objetivo) * (a1 - a0) / (o0 - o1), 1)
    return float(tabla[-1][0])


# ============================================================
# DIBUJO SOBRE EL VIDEO
# ============================================================
def dibujar(fr):
    h, w = fr.shape[:2]
    cv2.line(fr, (w // 2, 0), (w // 2, h), (200, 200, 0), 1, cv2.LINE_AA)      # guía: centro de la imagen
    modelo = CAL.get("modelo")
    if modelo and modelo["tipo"] == "linea_v":
        a, b, c = modelo["M"]
        pu, qu = modelo["u_fit"]
        cv2.line(fr, (int(qu), 0), (int(pu * h + qu), h), (80, 220, 120), 1, cv2.LINE_AA)
        ys = [p["y"] for p in CAL["puntos"]]
        for y in np.arange(np.floor((min(ys) - 30) / 10) * 10, max(ys) + 31, 10):
            uu, vv = xy_a_pix(modelo, 0, y)
            if 0 <= vv < h:
                L = 10 if int(y) % 50 == 0 else 5
                cv2.line(fr, (int(uu - L), int(vv)), (int(uu + L), int(vv)), (80, 220, 120), 1, cv2.LINE_AA)
                if int(y) % 50 == 0:
                    cv2.putText(fr, f"{y:.0f}", (int(uu + 13), int(vv) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                                (80, 220, 120), 1, cv2.LINE_AA)
    if modelo and modelo["tipo"] in ("homografia", "afin") and CAL["puntos"]:
        xs = [p["x"] for p in CAL["puntos"]]
        ys = [p["y"] for p in CAL["puntos"]]
        x0, x1 = min(xs) - 40, max(xs) + 40
        y0, y1 = min(ys) - 40, max(ys) + 40
        paso = 20
        for x in np.arange(np.floor(x0 / paso) * paso, x1 + 1, paso):
            a, b = xy_a_pix(modelo, x, y0), xy_a_pix(modelo, x, y1)
            cv2.line(fr, tuple(int(t) for t in a), tuple(int(t) for t in b), (90, 90, 90), 1, cv2.LINE_AA)
        for y in np.arange(np.floor(y0 / paso) * paso, y1 + 1, paso):
            a, b = xy_a_pix(modelo, x0, y), xy_a_pix(modelo, x1, y)
            cv2.line(fr, tuple(int(t) for t in a), tuple(int(t) for t in b), (90, 90, 90), 1, cv2.LINE_AA)
    for i, p in enumerate(CAL["puntos"]):
        c = (int(p["u"]), int(p["v"]))
        cv2.circle(fr, c, 7, (80, 220, 120), 2, cv2.LINE_AA)
        cv2.putText(fr, f"{i + 1} ({p['x']:.0f},{p['y']:.0f})", (c[0] + 9, c[1] - 7),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (80, 220, 120), 1, cv2.LINE_AA)
    if POSE["pose"] and time.time() - POSE["t"] < 10:
        pz = POSE["pose"]
        cv2.polylines(fr, [np.array(pz["esquinas_px"], np.int32).reshape(-1, 1, 2)], True, (255, 0, 255), 2, cv2.LINE_AA)
        pl = POSE["plan"]
        if pl and pl.get("ok") and not pl.get("mover_carro_mm") and np.linalg.norm(np.array(POSE["pose"]["eje"])) > 0:
            import pose_caja
            Hinv = np.linalg.inv(np.array(CAL["modelo"]["M"]))
            P = np.array([pl["x"], pl["y"]])
            r = P / np.linalg.norm(P)
            t = np.array([-r[1], r[0]]) * (POSE["pose"]["huella"][1] / 2 + 8)     # dirección de cierre de los dedos
            a, b, c = pose_caja.a_imagen(Hinv, [P - t, P + t, P]).astype(int)
            cv2.line(fr, tuple(a), tuple(b), (0, 140, 255), 2, cv2.LINE_AA)
            cv2.circle(fr, tuple(c), 4, (0, 140, 255), -1, cv2.LINE_AA)
    if POSE["pose"] and time.time() - POSE["t"] < 10:
        for (a0, a1) in POSE["pose"].get("borde_px", []):            # borde de abajo usado (rojo)
            cv2.line(fr, (int(a0[0]), int(a0[1])), (int(a1[0]), int(a1[1])), (0, 0, 255), 3, cv2.LINE_AA)
    if QR["pts"] and time.time() - QR["t"] < 1.5:
        pts = np.array(QR["pts"], np.int32).reshape(-1, 1, 2)
        cv2.polylines(fr, [pts], True, (255, 200, 0), 2, cv2.LINE_AA)
        x0, y0 = int(min(p[0] for p in QR["pts"])), int(min(p[1] for p in QR["pts"]))
        cv2.putText(fr, f"QR: {QR['texto'][:30]}", (x0, max(15, y0 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 200, 0), 2, cv2.LINE_AA)
    if OBJ["u"] is not None:
        c = (int(OBJ["u"]), int(OBJ["v"]))
        cv2.drawMarker(fr, c, (60, 60, 255), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        cv2.putText(fr, f"({OBJ['x']:.0f}, {OBJ['y']:.0f})", (c[0] + 12, c[1] + 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (60, 60, 255), 2, cv2.LINE_AA)
    return fr


def _placeholder(texto):
    img = np.full((360, 640, 3), 24, np.uint8)
    cv2.putText(img, "Sin imagen de la camara", (150, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
    cv2.putText(img, texto[:70], (20, 210), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (120, 160, 255), 1)
    return img


# ============================================================
# RUTAS FLASK
# ============================================================
def ip_pc():
    import socket
    try:
        so = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        so.connect(("8.8.8.8", 80))
        ip = so.getsockname()[0]
        so.close()
        return ip
    except Exception:
        return None


def registrar(app, evento, ik_brazo, publicar_qr=None, get_valores=None):
    """evento(origen, texto): registra en Eventos. ik_brazo(x,y,z) -> (angulos, error, nota).
    publicar_qr(resultado, texto): le manda al robot la respuesta del QR."""
    cargar()
    _qr["evento"], _qr["publicar"] = evento, publicar_qr
    _ext["ik"], _ext["valores"] = ik_brazo, get_valores
    if cv2 is not None and _qr["hilo"] is None:
        _qr["hilo"] = threading.Thread(target=_qr_loop, daemon=True)
        _qr["hilo"].start()

    @app.route("/cam")
    def cam_pagina():
        return render_template("cam.html")

    @app.route("/api/cam/frame", methods=["POST"])
    def cam_frame():
        if cv2 is None:
            return jsonify({"ok": False, "error": FALTA_CV}), 503
        datos = request.get_data(cache=False)
        if not datos or len(datos) > 3_000_000:
            return jsonify({"ok": False, "error": "cuadro vacío o demasiado grande"}), 400
        if not CAM.es_celular():                 # el celular toma el control de la cámara
            with _lock_cal:
                CAL["url"] = "celular"
                CAM.configurar("celular")
                guardar()
            evento("panel", f"Visión: la cámara ahora es el celular ({request.remote_addr})")
        if not CAM.recibir(datos, request.remote_addr):
            return jsonify({"ok": False, "error": "no se pudo decodificar el JPEG"}), 400
        from urllib.parse import unquote
        foco = unquote(request.headers.get("X-Foco", ""))
        rango = request.headers.get("X-Foco-Rango", "")
        if rango:
            try:
                a, b = (float(x) for x in rango.split(","))
                FOCO["rango"] = (a, b)
            except ValueError:
                pass
        if foco and foco != FOCO["estado"]:
            FOCO["estado"] = foco
            if not FOCO["barriendo"]:
                evento("panel", f"Cámara: enfoque {foco}")
        reciente = QR["texto"] if time.time() - QR["t"] < 1.5 else None
        enfocar, FOCO["pedido"] = FOCO["pedido"], False
        r = {"ok": True, "qr": reciente, "pedido": bool(PEDIDO["hasta"]), "enfocar": enfocar}
        if FOCO["cmd_nuevo"]:
            r["foco_dist"], FOCO["cmd_nuevo"] = FOCO["cmd"], False
        return jsonify(r)

    @app.route("/api/cam/enfocar", methods=["POST"])
    def cam_enfocar():
        """Si el celular informa el rango de enfoque: barrido automático (prueba distancias y deja la más nítida).
        Si no: le pide que enfoque una vez él solo."""
        if enfocar(bloquear=False):
            return jsonify({"ok": True, "estado": "buscando el mejor enfoque (unos 15 s)"})
        FOCO["pedido"] = True
        evento("panel", "Cámara: pedido de enfoque enviado al celular")
        return jsonify({"ok": True, "estado": FOCO["estado"]})

    @app.route("/video_feed")
    def video_feed():
        if cv2 is None:
            return Response(FALTA_CV, status=503)

        def gen():
            while True:
                CAM.asegurar()
                fr, t, err = CAM.ultimo()
                if fr is None or time.time() - t > 3:
                    img = _placeholder(err or "esperando video...")
                else:
                    with _lock_cal:
                        img = dibujar(fr)
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n"
                time.sleep(0.1)
        return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api/vision/foto")
    def api_vision_foto():
        """Cuadro crudo (sin dibujos). Con ?guardar=1 lo guarda en foto_camara.jpg al lado del panel."""
        fr, t, err = CAM.ultimo()
        if fr is None:
            return jsonify({"ok": False, "error": err or "sin imagen"}), 503
        ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if request.args.get("guardar"):
            ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "foto_camara.jpg")
            with open(ruta, "wb") as f:
                f.write(buf.tobytes())
            return jsonify({"ok": True, "archivo": ruta})
        return Response(buf.tobytes(), mimetype="image/jpeg")

    @app.route("/api/vision")
    def api_vision():
        fr, t, err = CAM.ultimo()
        return jsonify({"ok": True, "cv": cv2 is not None, "cal": CAL,
                        "camara": {"ok": fr is not None and time.time() - t < 3, "error": err,
                                   "ancho": None if fr is None else fr.shape[1],
                                   "alto": None if fr is None else fr.shape[0],
                                   "celular": CAM.es_celular(), "fps": CAM.fps if CAM.es_celular() else None,
                                   "cliente": CAM.cliente},
                        "qr": {"texto": QR["texto"], "edad": round(time.time() - QR["t"], 1) if QR["t"] else None,
                               "pedido": bool(PEDIDO["hasta"])},
                        "ip_pc": ip_pc()})

    @app.route("/api/vision/config", methods=["POST"])
    def api_vision_config():
        b = request.get_json(force=True) or {}
        with _lock_cal:
            if "url" in b and b["url"] != CAL["url"]:
                CAL["url"] = str(b["url"]).strip()
                CAM.configurar(CAL["url"])
            if "y_fija" in b:
                CAL["y_fija"] = None if b["y_fija"] in (None, "") else float(b["y_fija"])
            if "z_agarre" in b:
                CAL["z_agarre"] = float(b["z_agarre"])
            if "modo_linea" in b and bool(b["modo_linea"]) != bool(CAL.get("modo_linea")):
                CAL["modo_linea"] = bool(b["modo_linea"])
                CAL["modelo"] = None           # cambió el tipo de calibración: hay que recalcular
            if "caja_dims" in b:
                CAL["caja_dims"] = sorted([float(x) for x in b["caja_dims"]][:3], reverse=True)
            if b.get("caja_nueva"):
                n = str(b["caja_nueva"]).strip().lower()
                CAL.setdefault("cajas", {})[n] = {"dims": list(CAL["caja_dims"]), "color": None}
                CAL["caja_activa"], CAL["color"] = n, None
            if b.get("caja_activa") and b["caja_activa"] in (CAL.get("cajas") or {}):
                c = CAL["cajas"][b["caja_activa"]]
                CAL["caja_activa"], CAL["caja_dims"], CAL["color"] = b["caja_activa"], list(c["dims"]), c.get("color")
            if "apertura_mm" in b:
                CAL["apertura_mm"] = float(b["apertura_mm"])
            if "tol_ang" in b:
                CAL["tol_ang"] = float(b["tol_ang"])
            if "largo_dedos" in b:
                CAL["largo_dedos"] = float(b["largo_dedos"])
            if "dz_agarre" in b:
                CAL["dz_agarre"] = float(b["dz_agarre"])
            if "apriete_mm" in b:
                CAL["apriete_mm"] = float(b["apriete_mm"])
            if "pinza_tabla" in b:
                CAL["pinza_tabla"] = [[float(a), float(o)] for a, o in b["pinza_tabla"]]
            if "qr_auto" in b:
                CAL["qr_auto"] = bool(b["qr_auto"])
            if "qr_esperado" in b:
                CAL["qr_esperado"] = str(b["qr_esperado"] or "").strip()
            guardar()
        return jsonify({"ok": True, "cal": CAL})

    @app.route("/api/vision/punto", methods=["POST"])
    def api_vision_punto():
        b = request.get_json(force=True) or {}
        try:
            p = {k: round(float(b[k]), 1) for k in ("u", "v", "x", "y")}
        except (KeyError, ValueError, TypeError):
            return jsonify({"ok": False, "error": "faltan u, v, x, y"}), 400
        with _lock_cal:
            CAL["puntos"].append(p)
            guardar()
        evento("panel", f"Visión: punto {len(CAL['puntos'])} = píxel ({p['u']:.0f}, {p['v']:.0f}) -> ({p['x']}, {p['y']}) mm")
        return jsonify({"ok": True, "cal": CAL})

    @app.route("/api/vision/borrar", methods=["POST"])
    def api_vision_borrar():
        b = request.get_json(force=True) or {}
        with _lock_cal:
            i = b.get("i")
            if i is None:
                CAL["puntos"] = []
                CAL["modelo"] = None
            elif 0 <= int(i) < len(CAL["puntos"]):
                CAL["puntos"].pop(int(i))
            guardar()
        return jsonify({"ok": True, "cal": CAL})

    @app.route("/api/vision/calcular", methods=["POST"])
    def api_vision_calcular():
        with _lock_cal:
            modelo, err = ajustar(CAL["puntos"])
            if err:
                return jsonify({"ok": False, "error": err})
            CAL["modelo"] = modelo
            guardar()
        evento("panel", f"Visión: calibración {modelo['tipo']} con {len(CAL['puntos'])} puntos, "
                        f"error máximo {modelo['error_max']} mm")
        return jsonify({"ok": True, "cal": CAL})

    def _resultado(u, v, mensaje=None):
        with _lock_cal:
            punto, err = apuntar(u, v)
        if err:
            return jsonify({"ok": False, "error": err})
        angs, ierr, nota = ik_brazo(punto["x"], punto["y"], punto["z"])
        return jsonify({"ok": True, "u": round(u, 1), "v": round(v, 1), "punto": punto, "angulos": angs,
                        "ik_error": ierr, "nota": nota, "mensaje": mensaje})

    @app.route("/api/vision/apuntar", methods=["POST"])
    def api_vision_apuntar():
        b = request.get_json(force=True) or {}
        try:
            return _resultado(float(b["u"]), float(b["v"]))
        except (KeyError, ValueError, TypeError):
            return jsonify({"ok": False, "error": "faltan u, v"}), 400

    @app.route("/api/vision/detectar", methods=["POST"])
    def api_vision_detectar():
        """Con u,v: toma el color de ese píxel como referencia y busca el objeto ahí.
        Sin u,v: busca el objeto del color guardado en toda la imagen."""
        if cv2 is None:
            return jsonify({"ok": False, "error": FALTA_CV})
        b = request.get_json(force=True) or {}
        fr, t, err = CAM.ultimo()
        if fr is None or time.time() - t > 3:
            return jsonify({"ok": False, "error": f"Sin imagen de la cámara ({err})"})
        semilla = None
        if b.get("u") is not None:
            semilla = (float(b["u"]), float(b["v"]))
            with _lock_cal:
                CAL["color"] = color_en(fr, *semilla)
                guardar()
        if not CAL.get("color"):
            return jsonify({"ok": False, "error": "Primero hacé clic sobre el objeto para tomar su color"})
        if es_2d():
            pose, plan, err = analizar_caja(fr)
            if err:
                return jsonify({"ok": False, "error": err})
            import pose_caja
            texto = pose_caja.describir(pose, plan)
            if not plan["ok"] or plan["mover_carro_mm"]:
                # igual se ofrece el centro de la caja para agarrarla a mano ("Agarrar igual")
                fz = {"x": round(pose["centro"][0], 1), "y": round(pose["centro"][1], 1),
                      "z": round(max(10.0, pose["alto"] / 2.0) + float(CAL.get("dz_agarre", -20)), 1),
                      "grip": grip_para_ancho(min(pose["huella"]))}
                fa, fe, fn = ik_brazo(fz["x"], fz["y"], fz["z"])
                if plan["ok"]:
                    texto += ". En la misión el carro se mueve solo; acá movelo a mano o usá Agarrar igual."
                return jsonify({"ok": False, "error": texto, "pose": pose, "plan": plan,
                                "forzado": fz, "forzado_angulos": fa, "forzado_ik_error": fe})
            punto = {"x": plan["x"], "y": plan["y"], "z": plan["z"], "grip": plan.get("grip")}
            OBJ.update(u=None, v=None, x=plan["x"], y=plan["y"])
            angs, ierr, nota = ik_brazo(punto["x"], punto["y"], punto["z"])
            pu, pv = xy_a_pix(CAL["modelo"], plan["x"], plan["y"])
            return jsonify({"ok": True, "u": round(pu, 1), "v": round(pv, 1), "punto": punto, "angulos": angs,
                            "ik_error": ierr, "nota": nota, "mensaje": texto, "pose": pose, "plan": plan})
        d = detectar_info(fr, CAL["color"])
        if d is None:
            return jsonify({"ok": False, "error": f"No encontré un objeto de ese color (HSV {CAL['color']})"})
        # igual que la misión: el borde de abajo de la caja (apoya en la tarima) y de ahí al centro
        mitad = 15.0
        try:
            import mision_rastrojero
            mitad = float(mision_rastrojero.CFG.get("caja_mitad_mm", 15))
        except Exception:
            pass
        r = _resultado(d["u"], d["v_base"], f"caja detectada por color (borde de abajo; centro = borde − {mitad:.0f} mm)")
        j = r.get_json()
        if j.get("ok"):
            j["punto"]["y"] = round(j["punto"]["y"] - mitad, 1)
            OBJ["y"] = j["punto"]["y"]
            j["angulos"], j["ik_error"], j["nota"] = ik_brazo(j["punto"]["x"], j["punto"]["y"], j["punto"]["z"])
        return jsonify(j)
