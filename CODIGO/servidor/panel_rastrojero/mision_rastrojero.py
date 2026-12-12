# -*- coding: utf-8 -*-
"""
mision_rastrojero.py  -  Misión: N posiciones, una caja en cada una
--------------------------------------------------------------------
La coordina el server (no el ESP32). Para cada posición de la lista (QR esperados, ej. "POS1,POS2"):
  1. El carro sigue la línea (linea_obj) hasta la próxima marca (3 sensores en negro).
  2. En la marca el carro pide QR; la cámara lo lee y tiene que coincidir con el de esa posición.
  3. El carro avanza de a pulsos lentos mientras la cámara busca la caja (color guardado en Visión)
     hasta que la caja queda sobre la recta calibrada (modo línea).
  4. El brazo hace "agarrar" en ese punto, vuelve a home y deja la caja en la caja del carro ("dejar en caja n").
Después de la última posición, el carro sigue la línea hasta la marca de DESCARGA (se queda unos segundos) y de ahí
hasta la última marca, la zona de CARGA de batería (5 estaciones en total: POS1, POS2, POS3, descarga, carga).

09/12: la misión recorre SIEMPRE las estaciones en orden (la línea tiene las marcas en ese orden); en las posiciones
con caja "-" frena en la marca, lee el QR y sigue sin agarrar nada. Antes de moverse habilita servos y NEMA solos y
lleva el brazo a home (base en el 0 del encoder).

Cualquier STOP del panel la aborta. Si algo falla, el carro se frena y se explica por qué.

Necesita el firmware del carro del 24/11 (mover con "vel", linea con "ignorar_ms").
"""

import json
import os
import threading
import time

import numpy as np

CFG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mision_config.json")

DEFAULT = {
    "vel": 60,             # % de velocidad de los pulsos de búsqueda
    "pulso_ms": 150,       # largo máximo de cada pulso de búsqueda
    "pulso_min_ms": 60,    # pulso mínimo (para el ajuste fino)
    "espera_ms": 500,      # quieto después de cada pulso antes de mirar (imagen sin movimiento)
    "tol_px": 10,          # la caja está "centrada" si queda a menos de esto de la recta verde
    "max_pulsos": 40,      # si en tantos pulsos no la centra, falla
    "caja_mitad_mm": 15,   # mitad de la profundidad de la caja: del borde que ve la cámara al centro
    "ignorar_ms": 1500,    # al salir de la marca de la caja, no frenar en ella
    "timeout_linea_s": 90,
    "timeout_agarre_s": 60,
    "qr_obligatorio": True,  # sin QR leído (o distinto del esperado) no sigue
    "mm_por_ms": 0.12,     # (calibración 2D) cuánto retrocede el carro por ms de pulso a 'vel'; se corrige solo
    "mm_por_ms_linea": 0.2,  # (calibración 2D) cuánto avanza siguiendo la línea por ms (velocidad de línea); se corrige solo
    "avance_linea": True,  # al buscar la caja, avanzar SIGUIENDO LA LÍNEA (firmware del carro con "linea_ms")
    "paso_max_mm": 30,     # (calibración 2D) cada movimiento de ajuste es como mucho esto; después vuelve a medir
    "posiciones": "POS1,POS2,POS3",  # QR de cada posición de agarre, en orden (se recorren todas: la línea las tiene en ese orden)
    "enfocar_caja": True,  # antes de buscar la caja en cada posición, enfocar la cámara (barrido, ~10 s)
    "cajas_pos": "",       # caja de cada posición (perfiles de Visión), en el mismo orden (ej. "amarilla,gotas,-"); "-" = esa posición no agarra nada; vacío = la activa en todas
    "dejar": True,         # después de agarrar, dejarla en la caja del carro
    "caja_n": 1,           # qué posición de caja usar para dejar (br_cajaN_* en Parámetros → Brazo · tareas)
    "timeout_dejar_s": 60,
    "avance_qr_mm": 100,   # 01/12: con el QR leído, avanzar esto por la línea antes de buscar (la caja siempre está más adelante del QR)
    "busqueda_continua": True,  # 06/12: mientras todavía no vio la caja, avanzar en forma continua y lenta (un solo "mover" largo mirando cada cuadro) en vez de pulsos con pausas
    "vel_busqueda": 45,    # 06/12: % de velocidad de ese avance continuo (más bajo = más lento; si el carro no arranca, subirlo)
    "ms_busqueda": 1500,   # 06/12: tiempo máximo de cada tramo de avance continuo antes de volver a evaluar
    "lin_escala_busqueda": 32,   # 06/12: velocidad de línea (lin_escala %) mientras busca la caja siguiendo la línea (lenta)
    "foco_fijo_m": 0.10,         # 06/12: enfoque fijo (m) sobre la caja en vez del barrido (con el barrido a veces elegía 0.10 o 1.00 y la caja salía borrosa). 0 = usar barrido
    "foco_dmax_m": 1.0,          # distancia máxima que prueba el barrido (solo si foco_fijo_m = 0)
    "lin_escala_normal": 46,     # 06/12: valor al que se vuelve (el lin_escala normal del carro)
    "ms_busqueda_total": 5000,  # 06/12: tope de avance total buscando la caja (si no la ve en ese tiempo, falla y frena)
    "conf_min": 0.3,       # 06/12: una detección con confianza menor a esto se descarta (cuenta como "no se ve la caja")
    "auto_brazo": True,    # 09/12: al iniciar, energiza servos, habilita el NEMA y lleva el brazo a home (base en el 0 del encoder) antes de mover el carro
    "timeout_brazo_s": 30, # 09/12: tiempo máximo para esa preparación del brazo
    "kick_suave": True,    # 09/12: durante la misión el arranque de las ruedas usa el impulso suave de la línea (sin el tirón de 255 PWM al ir hacia atrás)
    "cam_lat_ms": 600,     # 11/12: latencia de la cámara (captura -> servidor): tras frenar se espera esto antes de mirar, para no analizar un cuadro viejo (de cuando el carro todavía se movía)
    "avance_qr_ms": 1000,  # 11/12: tras leer el QR avanza por la línea este tiempo (a velocidad de búsqueda) antes de buscar la caja; 0 = usar avance_qr_mm
    "conf_primera": 0.5,   # 11/12: la PRIMERA vez que ve la caja exige esta confianza (evita que una detección falsa, ej. el cartel del QR, lo haga ir hacia atrás)
    "descarga_s": 5,       # 09/12: segundos quieto en la marca de descarga (4ª estación)
    "avance_carga_mm": 0,  # 09/12: en la última marca (zona de carga) avanza esto por la línea para hacer contacto con el tótem; 0 = se queda en la marca
    "mm_ref_lin": 46,      # (interno) lin_escala con el que se midió mm_por_ms_linea
    "mm_ref_vel": 60,      # (interno) vel con el que se midió mm_por_ms
}
CFG = dict(DEFAULT)
EST = {"activa": False, "fase": "inactiva", "detalle": "", "log": [], "inicio": None}

_ctx = {}
_abort = threading.Event()
_hilo = {"t": None}


class Abortada(Exception):
    pass


class Falla(Exception):
    pass


# ------------------------------------------------------------ config
def cargar():
    try:
        with open(CFG_FILE, encoding="utf-8") as f:
            d = json.load(f)
        for k in DEFAULT:
            if k in d:
                CFG[k] = type(DEFAULT[k])(d[k])
    except FileNotFoundError:
        pass
    except Exception as ex:
        print(f"[misión] config inválida: {ex}")
    # 09/12: el avance y el retroceso de la búsqueda van a la MISMA velocidad (lin_escala_busqueda). Las velocidades
    # medidas (mm por ms) se reescalan a esa velocidad la primera vez; después se corrigen solas.
    sb = float(CFG["lin_escala_busqueda"])
    if CFG["mm_ref_lin"] > 0 and abs(CFG["mm_ref_lin"] - sb) > 0.5:
        CFG["mm_por_ms_linea"] = round(CFG["mm_por_ms_linea"] * sb / CFG["mm_ref_lin"], 3)
        CFG["mm_ref_lin"] = int(sb)
    if CFG["mm_ref_vel"] > 0 and abs(CFG["mm_ref_vel"] - sb) > 0.5:
        CFG["mm_por_ms"] = round(CFG["mm_por_ms"] * sb / CFG["mm_ref_vel"], 3)
        CFG["mm_ref_vel"] = int(sb)


def guardar():
    with open(CFG_FILE, "w", encoding="utf-8") as f:
        json.dump(CFG, f, indent=2, ensure_ascii=False)


# ------------------------------------------------------------ utilidades
def _log(txt):
    EST["log"].append(f"{time.strftime('%H:%M:%S')}  {txt}")
    EST["log"] = EST["log"][-60:]
    _ctx["E"].evento("misión", txt)


def _fase(f, det=""):
    EST["fase"], EST["detalle"] = f, det
    _log(f + (f" · {det}" if det else ""))


def _detalle(det):
    EST["detalle"] = det


def _dormir(s):
    if _abort.wait(s):
        raise Abortada()


def _ultimo_id():
    E = _ctx["E"]
    with E.lock:
        return E.ev_id


def _esperar_evento(pred, timeout_s, desde_id):
    """Espera un evento (id > desde_id) que cumpla pred. Devuelve el evento o None si vence."""
    E = _ctx["E"]
    hasta = time.time() + timeout_s
    visto = desde_id
    while time.time() < hasta:
        with E.lock:
            nuevos = [e for e in E.eventos if e["id"] > visto]
        for e in nuevos:
            visto = e["id"]
            if pred(e):
                return e
        _dormir(0.1)
    return None


def _robot(cmd, qos=0):
    if not _ctx["publicar"](_ctx["T_CMD"], cmd, qos=qos):
        raise Falla("broker desconectado")


def _pulso(direc, ms, vel):
    desde = _ultimo_id()
    _robot({"c": "mover", "dir": direc, "ms": int(ms), "vel": int(vel)}, qos=1)
    ev = _esperar_evento(lambda e: e["o"] == "robot" and e["x"].startswith("pulso ") and "terminado" in e["x"],
                         ms / 1000.0 + 2.5, desde)
    if ev is None:
        raise Falla("el carro no confirmó el pulso (¿está cargado el firmware del carro del 24/11?)")


def _avance_linea(ms):
    """Avanza siguiendo la línea ms milisegundos (a la velocidad de línea). Si pierde la línea, el carro
    la busca solo y ese tiempo no cuenta."""
    desde = _ultimo_id()
    _robot({"c": "linea_ms", "ms": int(ms)}, qos=1)
    ev = _esperar_evento(lambda e: e["o"] == "robot" and (
        (e["x"].startswith("pulso linea") and "terminado" in e["x"]) or "linea NO recuperada" in e["x"]
        or "comando desconocido" in e["x"]), ms / 1000.0 + 25.0, desde)
    if ev is None:
        raise Falla("el carro no confirmó el avance siguiendo la línea")
    if "comando desconocido" in ev["x"]:
        raise Falla("el firmware del carro no tiene 'linea_ms': flashear el Rastrojero_Pruebas del 24/11 (noche)")
    if "NO recuperada" in ev["x"]:
        raise Falla("el carro perdió la línea buscando la caja y no la recuperó")


def _cuadro_nuevo(despues_de, timeout_s=3.0):
    V = _ctx["V"]
    hasta = time.time() + timeout_s
    while time.time() < hasta:
        fr, t, err = V.CAM.ultimo()
        if fr is not None and t > despues_de:
            return fr, t
        _dormir(0.05)
    raise Falla("no llegan imágenes de la cámara")


def _medir_una(fr):
    V = _ctx["V"]
    d = V.detectar_info(fr, V.CAL["color"])
    if d is None:
        return None
    m = V.CAL["modelo"]
    d["desvio"] = d["u"] - V.u_linea(m, d["v_base"])
    return d


def _medir(espera_s):
    """Mira dos cuadros nuevos (tomados con el carro quieto) y promedia lo que encuentre."""
    t0 = time.time() + espera_s
    _dormir(espera_s)
    fr1, t1 = _cuadro_nuevo(t0)
    fr2, _ = _cuadro_nuevo(t1)
    ds = [d for d in (_medir_una(fr1), _medir_una(fr2)) if d]
    if not ds:
        return None
    d = {k: sum(x[k] for x in ds) / len(ds) for k in ("u", "v", "v_base", "desvio", "area")}
    V = _ctx["V"]
    x, y_borde = V.pix_a_xy(V.CAL["modelo"], d["u"], d["v_base"])
    d["x"], d["y"] = x, y_borde - CFG["caja_mitad_mm"]          # Y negativo = hacia afuera: el centro está más lejos
    V.OBJ.update(u=d["u"], v=d["v_base"], x=d["x"], y=d["y"])     # cruz roja en el video
    return d


# ------------------------------------------------------------ pasos
def _chequeos():
    E, V = _ctx["E"], _ctx["V"]
    ahora = time.time()
    if ahora - E.tel_ts > 3:
        raise Falla("el carro está offline")
    if ahora - E.brazo_tel_ts > 3:
        raise Falla("el brazo está offline")
    bt = E.brazo_tel or {}
    if not CFG["auto_brazo"]:                      # 09/12: con auto_brazo la misión los prepara sola (_preparar_brazo)
        if not bt.get("sv"):
            raise Falla("los servos del brazo no están energizados (pestaña Brazo → Energizar servos)")
        if not bt.get("mot"):
            raise Falla("el NEMA no está habilitado (pestaña Brazo → Habilitar NEMA)")
    fr, t, err = V.CAM.ultimo()
    if fr is None or ahora - t > 3:
        raise Falla(f"la cámara no está mandando imagen ({err})")
    if not V.CAL.get("modelo"):
        raise Falla("la cámara no está calibrada (Visión → Calibrar)")
    ests = _estaciones()
    nombres = [e["caja"] for e in ests if e["caja"]]
    if nombres:                                    # 09/12: cada posición con su caja: que existan y tengan color
        cajas = V.CAL.get("cajas") or {}
        for nom in dict.fromkeys(nombres):
            if nom not in cajas:
                raise Falla(f"no hay una caja llamada '{nom}' (cajas: {', '.join(cajas) or 'ninguna'})")
            if not cajas[nom].get("color"):
                raise Falla(f"la caja '{nom}' todavía no tiene color: en Visión elegila, poné Detectar por color y hacé clic sobre ella")
    elif any(e["caja"] == "" for e in ests) and not V.CAL.get("color"):
        raise Falla("falta el color de la caja: en Visión elegí 'Detectar por color' y hacé clic sobre la caja")
    if CFG["dejar"]:
        n = int(CFG["caja_n"])
        for suf, nombre in (("a", "aproximación"), ("", "dejar")):
            px, py, pz = (E.valores.get(f"br_caja{n}_{suf}{e}") for e in "xyz")
            _, err, _ = _ctx["ik"](px, py, pz)
            if err:
                raise Falla(f"la caja {n} del carro no está bien configurada: punto de {nombre} ({px}, {py}, {pz}): {err}")
    if not E.valores.get("lin_marca", 1):
        raise Falla("'Frenar en la marca' (lin_marca) está desactivado")
    if E.valores.get("marca_espera", 0) != 0:      # que el carro se quede en la marca hasta que la misión decida
        with E.lock:
            E.valores["marca_espera"] = 0
            E.sin_guardar = True
        _ctx["publicar"](_ctx["T_CONFIG"], {"set": {"marca_espera": 0}}, qos=1)
        _log("marca_espera pasado a 0 (el carro espera en la marca a la misión). Acordate de Guardar.")


def _tel():
    E = _ctx["E"]
    with E.lock:
        return dict(E.brazo_tel or {}), E.brazo_tel_ts


def _esperar_tel(cond, timeout_s, texto):
    """Espera a que la telemetría del brazo cumpla cond(tel). Falla con 'texto' si vence."""
    hasta = time.time() + timeout_s
    while time.time() < hasta:
        tel, ts = _tel()
        if time.time() - ts < 3 and cond(tel):
            return tel
        _dormir(0.15)
    raise Falla(texto)


def _preparar_brazo():
    """09/12: antes de mover el carro: energiza los servos, habilita el NEMA (el firmware lo sincroniza con el encoder)
    y manda el brazo a home, con la base en el 0 del encoder. Recién ahí empieza la misión."""
    E = _ctx["E"]
    if not CFG["auto_brazo"]:
        return
    tmax = float(CFG["timeout_brazo_s"])
    _fase("preparando el brazo", "servos y NEMA")
    tel, _ = _tel()
    if not tel.get("sv"):
        if not _ctx["cmd_brazo"]({"c": "servos", "en": 1}, qos=1):
            raise Falla("broker desconectado")
        _esperar_tel(lambda t: bool(t.get("sv")), 6, "los servos del brazo no se energizaron")
        _log("servos energizados")
    if not tel.get("mot"):
        if not _ctx["cmd_brazo"]({"c": "motor", "en": 1}, qos=1):
            raise Falla("broker desconectado")
        _esperar_tel(lambda t: bool(t.get("mot")), 6, "el NEMA no se habilitó")
        _log("NEMA habilitado")
    tel, _ = _tel()
    if tel.get("mag") != "ok":
        raise Falla(f"el encoder de la base no tiene lectura válida (estado: {tel.get('mag')}): no se puede llevar la base al 0")
    hh = float(E.valores.get("br_home_hom", 90))
    hc = float(E.valores.get("br_home_codo", 90))
    _fase("preparando el brazo", "llevando la base al 0 del encoder (home)")
    if not _ctx["cmd_brazo"]({"c": "home"}, qos=1):
        raise Falla("broker desconectado")
    _dormir(0.8)                                   # que el brazo arranque el movimiento antes de mirar la telemetría
    quieto_desde = [None]

    def en_home(t):
        ok = (not t.get("mov")) and abs(float(t.get("b", 99))) <= 1.0
        if t.get("h") is not None:
            ok = ok and abs(float(t["h"]) - hh) <= 4.0
        if t.get("c") is not None:
            ok = ok and abs(float(t["c"]) - hc) <= 4.0
        if not ok:
            quieto_desde[0] = None
            return False
        quieto_desde[0] = quieto_desde[0] or time.time()
        return time.time() - quieto_desde[0] >= 1.0   # estable 1 s
    tel = _esperar_tel(en_home, tmax, f"el brazo no llegó a home (base en 0°) en {tmax:.0f} s")
    _log(f"brazo en home · base {float(tel.get('b', 0)):+.1f}° (encoder {tel.get('enc', '—')})")


def _set_lin_escala(v):
    try:
        _ctx["publicar"](_ctx["T_CONFIG"], {"set": {"lin_escala": int(v)}}, qos=1)
    except Exception:
        pass
    _dormir(0.25)


def _lin_escala_normal():
    return int(_ctx["E"].valores.get("lin_escala", CFG["lin_escala_normal"]))


def _set_obs(on):
    """11/12: activa/desactiva la detección de obstáculos del carro (con 0 no frena ni esquiva: el tótem de carga es un 'obstáculo')."""
    try:
        _ctx["publicar"](_ctx["T_CONFIG"], {"set": {"obs_activo": 1 if on else 0}}, qos=1)
    except Exception:
        pass
    _dormir(0.3)


def _kick_suave(on):
    """09/12: 'mover' (marcha atrás) arrancaba con el impulso general (255 PWM · 100 ms, escalonado 40 ms) y daba un tirón;
    la línea usa el suyo (lin_kick_*). Durante la misión se iguala el general al de la línea y al final se restaura."""
    if not CFG["kick_suave"]:
        return
    v = _ctx["E"].valores
    if on:
        sets = {"kick_duty": int(v.get("lin_kick_duty", 200)), "kick_ms": int(v.get("lin_kick_ms", 40)),
                "kick_paso": int(v.get("lin_kick_paso", 15))}
    else:
        sets = {"kick_duty": int(v.get("kick_duty", 255)), "kick_ms": int(v.get("kick_ms", 100)),
                "kick_paso": int(v.get("kick_paso", 40))}
    try:
        _ctx["publicar"](_ctx["T_CONFIG"], {"set": sets}, qos=1)
    except Exception:
        pass


def _seguir_hasta_marca(cmd, texto_marca, ignorar, que):
    c = dict(cmd)
    if ignorar:
        c["ignorar_ms"] = CFG["ignorar_ms"]
    desde = _ultimo_id()
    _robot(c, qos=1)
    ev = _esperar_evento(lambda e: e["o"] == "robot" and e["x"].startswith(texto_marca),
                         CFG["timeout_linea_s"], desde)
    if ev is None:
        raise Falla(f"no llegó a {que} en {CFG['timeout_linea_s']} s")
    return time.time()


def _qr_visto(texto, desde_t, seg):
    """¿La cámara lee este QR (después de desde_t) dentro de seg segundos?"""
    V = _ctx["V"]
    hasta = time.time() + seg
    while time.time() < hasta:
        if V.QR["texto"] and V.QR["t"] >= desde_t and V.QR["texto"].strip() == texto:
            return True
        _dormir(0.2)
    return False


class MarcaVieja(Exception):
    pass


def _ir_a_marca(n, total, salir_de_marca):
    _fase(f"posición {n}/{total} · siguiendo la línea hasta la marca")
    return _seguir_hasta_marca({"c": "linea_obj"}, "MARCA: pidiendo QR", salir_de_marca, "la marca")


def _leer_qr(t_marca, esp, anteriores=(), obligatorio=None):
    E, V = _ctx["E"], _ctx["V"]
    _fase(f"leyendo el QR (se espera '{esp}')" if esp else "leyendo el QR")
    esp = (esp or "").strip()
    if obligatorio is None:
        obligatorio = CFG["qr_obligatorio"]
    limite = max(3.0, E.valores.get("qr_timeout", 8000) / 1000.0)

    def esperar(seg):
        hasta = time.time() + seg
        while time.time() < hasta:
            if V.QR["texto"] and V.QR["t"] >= t_marca - 0.5:
                return V.QR["texto"].strip()
            _dormir(0.2)
        return None

    # 01/12: si en 3 s no lo lee (desenfocado), enfoca la cámara y vuelve a intentar
    texto = esperar(min(3.0, limite))
    EST["enfocado"] = False
    if texto is None and CFG.get("enfocar_caja"):
        _fase("enfocando la cámara para leer el QR")
        if V.enfocar(bloquear=True, n=8, dmax_tope=1.0):
            EST["enfocado"] = True
            _fase(f"leyendo el QR (se espera '{esp}')" if esp else "leyendo el QR")
        texto = esperar(limite)
    elif texto is None:
        texto = esperar(limite - 3.0)
    if texto is None:
        if obligatorio:
            raise Falla(f"no se leyó ningún QR en {limite:.0f} s (¿está el QR frente a la cámara?)")
        _log("sin QR, sigue igual (QR obligatorio desactivado)")
        return
    if texto in anteriores and texto != esp:      # 09/12: cualquier estación ya pasada (no solo la anterior) = marca vieja
        raise MarcaVieja(texto)
    if esp and texto != esp:
        if obligatorio:
            raise Falla(f"el QR dice '{texto}' y se esperaba '{esp}'")
        _log(f"QR '{texto}' distinto del esperado '{esp}', sigue igual (QR obligatorio desactivado)")
        return
    _log(f"QR correcto: '{texto}'")


def _buscar_caja():
    _fase("buscando la caja")
    k = None                  # píxeles que se mueve la caja en la imagen por cada ms de avance
    prev = None               # (medición, dir, ms) del pulso anterior
    sin_mov = 0
    espera = CFG["espera_ms"] / 1000.0
    d = _medir(0.0)
    for i in range(CFG["max_pulsos"] + 1):
        if d is not None:
            _detalle(f"caja vista, corrida {d['desvio']:+.0f} px de la recta (Y ≈ {d['y']:.0f} mm)")
            if abs(d["desvio"]) <= CFG["tol_px"]:
                _log(f"caja centrada (corrida {d['desvio']:+.0f} px) en X {d['x']:.0f} · Y {d['y']:.0f} mm")
                return d
        else:
            _detalle("todavía no se ve la caja")

        # aprender cuánto se mueve la imagen por ms de avance
        if prev is not None and prev[0] is not None and d is not None:
            sentido = 1 if prev[1] == "adelante" else -1
            du = d["u"] - prev[0]["u"]
            if abs(du) < 2:
                sin_mov += 1
            else:
                sin_mov = 0
                k_nuevo = du / (sentido * prev[2])
                k = k_nuevo if k is None else 0.5 * k + 0.5 * k_nuevo
        if sin_mov >= 4:
            raise Falla("el carro no se mueve con los pulsos (subí 'vel' o 'pulso_ms')")
        if i == CFG["max_pulsos"]:
            break

        if d is not None and k:
            ms_necesarios = -d["desvio"] / k            # >0: adelante, <0: atrás
            direc = "adelante" if ms_necesarios > 0 else "atras"
            ms = min(CFG["pulso_ms"], max(CFG["pulso_min_ms"], abs(ms_necesarios) * 0.8))
        elif d is None and prev is not None and prev[0] is not None:
            direc = "atras" if prev[1] == "adelante" else "adelante"    # la tenía y la perdió: se pasó
            ms = CFG["pulso_min_ms"]
        else:
            direc, ms = "adelante", CFG["pulso_ms"]

        _pulso(direc, ms, CFG["vel"])
        prev = (d, direc, ms)
        d = _medir(espera)
    raise Falla(f"no pudo centrar la caja en {CFG['max_pulsos']} pulsos")


def _avanzar_tras_qr(mm):
    """La caja siempre está más adelante del QR: pasar la hoja del QR antes de empezar a buscar."""
    _fase("avanzando después del QR", f"{mm:.0f} mm")
    if CFG["avance_linea"]:
        v = max(0.01, CFG["mm_por_ms_linea"])
        _avance_linea(int(mm / v))
    else:
        v = max(0.01, CFG["mm_por_ms"])
        _pulso("adelante", int(mm / v), int(CFG["lin_escala_busqueda"]))
    _dormir(CFG["espera_ms"] / 1000.0)


def _frenar_carro():
    try:
        _ctx["publicar"](_ctx["T_CMD"], {"c": "stop"}, qos=1)
    except Exception:
        pass


def _avance_continuo_hasta_ver(vel, ms_max, conf_min, direc="adelante", entera=False):
    """06/12: se mueve despacio y SIN pausas (un solo "mover" de hasta ms_max) mirando cada cuadro nuevo de la cámara;
    frena apenas ve una caja con confianza >= conf_min (y, si entera=True, además sin cortar por los costados).
    Si pasa ms_max sin cumplirse, el carro frena solo. Devuelve los ms que se movió (aprox.)."""
    V = _ctx["V"]
    por_linea = (direc == "adelante" and CFG["avance_linea"])    # 06/12: hacia adelante SIEMPRE siguiendo la línea negra
    if por_linea:
        ms_max = min(ms_max, 5000)
    desde = _ultimo_id()
    t0 = time.time()
    if por_linea:
        _robot({"c": "linea_ms", "ms": int(ms_max)}, qos=1)
    else:                                                       # atrás: misma suavidad que adelante
        _robot({"c": "mover", "dir": direc, "ms": int(ms_max), "vel": int(vel)}, qos=1)
    t_cuadro = t0
    visto = False
    try:
        while (time.time() - t0) * 1000.0 < ms_max:
            try:
                fr, t_cuadro = _cuadro_nuevo(t_cuadro, timeout_s=1.5)
            except Falla:
                break
            pose, plan, err = V.analizar_caja(fr)
            if pose is not None and pose.get("confianza", 0.0) >= conf_min and not (entera and _cortada(pose)):
                visto = True
                break
    except BaseException:
        _frenar_carro()              # aborto o error: el carro no puede quedar andando
        raise
    hecho = min(ms_max, (time.time() - t0) * 1000.0)
    if visto:
        _frenar_carro()
        _log(f"veo la caja{' entera' if entera else ''}: freno (me moví ~{hecho:.0f} ms hacia {direc})")
    # espera la confirmación del carro (fin del pulso o STOP) antes de seguir
    ev = _esperar_evento(lambda e: e["o"] == "robot" and (e["x"] == "STOP" or "linea NO recuperada" in e["x"] or
                                                          (e["x"].startswith("pulso ") and "terminado" in e["x"])),
                         2.5 if visto else max(0.5, (ms_max - hecho) / 1000.0 + (25.0 if por_linea else 2.5)), desde)
    if por_linea and ev is not None and "NO recuperada" in ev["x"]:
        raise Falla("el carro perdió la línea buscando la caja y no la recuperó")
    return hecho


def _buscar_caja_2d():
    """Con calibración 2D: mide la pose de la caja y mueve el carro lo que haga falta para que quede
    al alcance y alineada con la pinza. Devuelve el plan de agarre."""
    _fase("buscando la caja (pose 2D)")
    V = _ctx["V"]
    import pose_caja
    espera = CFG["espera_ms"] / 1000.0
    v_atras = max(0.01, CFG["mm_por_ms"])
    v_adel = max(0.01, CFG["mm_por_ms_linea"]) if CFG["avance_linea"] else v_atras
    vel_de = lambda d: v_adel if d == "adelante" else v_atras
    previo = None                     # (centro X medido, dir, ms) del pulso anterior
    desde_visto = 0.0                 # mm estimados (con signo, + adelante) movidos desde la última vez que se vio la caja
    visto = False
    perdidas = 0
    pendiente = None                  # plan que queda listo al terminar el movimiento en curso
    ultimo = None                     # última medición completa: {"plan", "mov"} (mov = mm que se movió el carro desde entonces)
    OFFS = (0, 15, -15, 30, -30)      # si la pierde: probar estas posiciones (mm, + adelante) respecto de donde la vio por última vez
    ultima_dir = None                 # 06/12: sentido del último movimiento del carro
    busq_total = 0.0                  # 06/12: ms avanzados en total buscando la caja por primera vez
    vel_cont_atras = v_atras          # 09/12: adelante (línea) y atrás (mover) van a lin_escala_busqueda: mm/ms ya medidos a esa velocidad
    vel_cont = v_adel
    vel_b = int(CFG["lin_escala_busqueda"])
    lat = max(0.0, float(CFG["cam_lat_ms"])) / 1000.0
    t_quieto = time.time()            # 11/12: instante en que el carro quedó quieto; solo se miran cuadros llegados DESPUÉS de t_quieto + latencia
    _dormir(espera)
    for i in range(CFG["max_pulsos"] + 1):
        cont, tope_cont, entera_stop = False, 0, False     # 06/12: este movimiento es continuo (frena al cumplirse la condición)
        fr, _ = _cuadro_nuevo(t_quieto + lat)
        pose, plan, err = V.analizar_caja(fr)
        umbral = CFG["conf_min"] if visto else max(CFG["conf_min"], CFG["conf_primera"])   # 11/12: la primera vez se exige más
        if pose is not None and pose.get("confianza", 1.0) < umbral:
            # 06/12: detección dudosa (ej. solo la cara lateral de la caja): no se usa para moverse ni para agarrar
            _detalle(f"descarto una detección dudosa (confianza {pose.get('confianza', 0):.2f} < {umbral})")
            pose, plan, err = None, None, "confianza baja"
        if pendiente is not None and (pose is None or _cortada(pose)):
            # se completó el movimiento planeado pero la caja quedó en el borde de la imagen y ya no se mide
            # bien: se agarra según el último plan con la caja entera a la vista
            _log("la caja quedó en el borde de la imagen: agarro según la última medición completa")
            _guardar_vel(v_adel, v_atras)
            return pendiente
        pendiente = None
        if pose is not None:
            _detalle(pose_caja.describir(pose, plan))
            if previo is not None and previo[1] is not None:
                sentido = 1 if previo[1] == "adelante" else -1
                dx = pose["centro"][0] - previo[0]
                if abs(dx) > 3:                            # avanzar hace que la caja quede más atrás (X menor)
                    v_nueva = -dx / (sentido * previo[2])
                    if v_nueva > 0:
                        if previo[1] == "adelante" and CFG["avance_linea"]:
                            v_adel = 0.5 * v_adel + 0.5 * v_nueva
                        else:
                            v_atras = 0.5 * v_atras + 0.5 * v_nueva
                            if not CFG["avance_linea"]:
                                v_adel = v_atras
            if plan["ok"] and plan["mover_carro_mm"] == 0 and not _cortada(pose):   # caja entera a la vista
                _log(pose_caja.describir(pose, plan))
                _guardar_vel(v_adel, v_atras)
                return plan
            visto, desde_visto, perdidas = True, 0.0, 0
            if plan["ok"] and not _cortada(pose):
                ultimo = {"plan": plan, "mov": 0.0}
                s = plan["mover_carro_mm"]
                if abs(s) <= CFG["paso_max_mm"] and not _cortada(pose):
                    pendiente = dict(plan, mover_carro_mm=0)
                s = max(-CFG["paso_max_mm"], min(CFG["paso_max_mm"], s))
                direc = "adelante" if s > 0 else "atras"
                ms = max(CFG["pulso_min_ms"], abs(s) / vel_de(direc))
            elif _cortada(pose) or (pose.get("cortada") and not plan["ok"]):
                # se ve solo una parte: traerla al centro de la imagen (no se agarra así).
                # 06/12: también si se sale solo por arriba y el plan da mal (la medición de una caja cortada no
                # es confiable): el carro va adelante/atrás hasta verla entera. La dirección sale del centro de
                # la mancha en la imagen (en píxeles), no del centro estimado, que con la caja cortada falla.
                uc, vc = np.array(pose["borde_px"], float).reshape(-1, 2).mean(axis=0)   # borde de abajo visto (real)
                x_mancha = V.pix_a_xy(V.CAL["modelo"], uc, vc)[0]
                x_medio = V.pix_a_xy(V.CAL["modelo"], fr.shape[1] / 2, vc)[0]
                if not _cortada(pose) and abs(uc - fr.shape[1] / 2) < 0.15 * fr.shape[1]:
                    # ya está centrada a lo ancho y sigue saliéndose por arriba: el carro no lo puede arreglar
                    raise Falla(f"la caja está centrada pero se sale por arriba de la imagen ({plan['motivo']}): "
                                "queda muy lejos del carro o la cámara mira muy abajo")
                direc = "adelante" if x_mancha > x_medio else "atras"
                ms = max(CFG["pulso_min_ms"], min(CFG["paso_max_mm"], abs(x_mancha - x_medio)) / vel_de(direc))
                if CFG["busqueda_continua"]:          # 06/12: en vez de un pulso corto (impreciso), moverse despacio hasta verla entera
                    cont, tope_cont, entera_stop = True, min(CFG["ms_busqueda"], 1200), True
            else:
                raise Falla(plan["motivo"])
            previo = None if cont else (pose["centro"][0], direc, ms)
            _log(f"la veo: centro X {pose['centro'][0]:.0f} Y {pose['centro'][1]:.0f} · {pose['apoyo']} · "
                 f"{'cortada · ' if _cortada(pose) else ''}confianza {pose.get('confianza', 0):.2f} → {direc} {ms:.0f} ms")
        else:
            _detalle(f"no se ve la caja ({err})")
            if visto and CFG["busqueda_continua"]:
                # 06/12: la tenía y la perdió: vuelve DESPACIO (sin depender de cuántos mm se movió) hasta volver a verla;
                # si no, prueba hacia el otro lado y otra vez hacia donde la vio. Si no la recupera pero hay una medición
                # completa reciente, agarra con ella.
                if perdidas >= 3:
                    fb = _plan_corrido(ultimo)
                    if fb is not None:
                        _log(f"no la vuelvo a ver ({err}): agarro según la última medición completa, corrida "
                             f"{ultimo['mov']:+.0f} mm por lo que se movió el carro")
                        _guardar_vel(v_adel, v_atras)
                        return fb
                    raise Falla(f"se perdió la caja de vista y no se la pudo volver a encontrar ({err})")
                rev = "adelante" if ultima_dir == "atras" else "atras"
                opuesto = "adelante" if rev == "atras" else "atras"
                # 09/12: el primer intento vuelve solo lo que se movió desde que la vio (+2 cm), no cientos de mm
                mm_vuelta = abs(desde_visto) + 20.0
                t_rev = mm_vuelta / (vel_cont if rev == "adelante" else vel_cont_atras)
                t_rev = max(200.0, min(700.0 if rev == "atras" else 1500.0, t_rev))
                direc, tope_cont = ((rev, t_rev), (opuesto, 700 if opuesto == "atras" else 1800), (rev, 700 if rev == "atras" else 1800))[perdidas]
                perdidas += 1
                cont, entera_stop, ms = True, False, tope_cont
                _log(f"no se ve la caja ({err}) · la busco despacio hacia {direc}")
                previo = None
            elif visto:
                # 01/12: la tenía y la perdió: prueba volver a donde la vio, y después un poco adelante y un poco atrás
                # de ese lugar (OFFS). Si no la recupera pero hay una medición completa reciente, agarra con ella.
                delta = None
                while perdidas < len(OFFS):
                    objetivo = OFFS[perdidas]
                    perdidas += 1
                    d = objetivo - desde_visto
                    if abs(d) >= 4:
                        delta = d
                        break
                if delta is None:
                    fb = _plan_corrido(ultimo)
                    if fb is not None:
                        _log(f"no la vuelvo a ver ({err}): agarro según la última medición completa, corrida "
                             f"{ultimo['mov']:+.0f} mm por lo que se movió el carro")
                        _guardar_vel(v_adel, v_atras)
                        return fb
                    raise Falla(f"se perdió la caja de vista y no se la pudo volver a encontrar ({err})")
                direc = "adelante" if delta > 0 else "atras"
                ms = max(CFG["pulso_min_ms"], abs(delta) / vel_de(direc))
                _log(f"no se ve la caja ({err}) · la busco: {direc} {abs(delta):.0f} mm")
            elif CFG["busqueda_continua"]:                 # 06/12: todavía no la ve: avanza continuo y lento hasta verla
                if i == CFG["max_pulsos"]:
                    break
                if busq_total >= CFG["ms_busqueda_total"]:
                    raise Falla(f"avancé {busq_total:.0f} ms buscando la caja y no la veo: revisá la posición, el enfoque o la luz")
                ms_hecho = _avance_continuo_hasta_ver(vel_b, min(CFG["ms_busqueda"], CFG["ms_busqueda_total"] - busq_total), max(CFG["conf_min"], CFG["conf_primera"]))
                busq_total += ms_hecho
                ultima_dir = "adelante"
                mm_mov = ms_hecho * vel_cont
                desde_visto += mm_mov
                if ultimo is not None:
                    ultimo["mov"] += mm_mov
                previo = None
                t_quieto = time.time()
                _dormir(espera)
                continue
            else:                                          # todavía no la ve: avanza de a "Pulso ms"
                direc, ms = "adelante", CFG["pulso_ms"]
            previo = None
        if i == CFG["max_pulsos"]:
            break
        if cont:                                           # 06/12: movimiento continuo y lento con frenado por imagen
            ms = _avance_continuo_hasta_ver(vel_b, tope_cont, CFG["conf_min"], direc, entera_stop)
            mm_mov = ms * (vel_cont if direc == "adelante" else -vel_cont_atras)
        else:
            if direc == "adelante" and CFG["avance_linea"]:
                _avance_linea(ms)
            else:
                _pulso(direc, ms, vel_b)                    # 09/12: atrás a la misma velocidad de búsqueda que adelante
            mm_mov = ms * vel_de(direc) * (1 if direc == "adelante" else -1)   # mm estimados
        ultima_dir = direc
        desde_visto += mm_mov
        if ultimo is not None:
            ultimo["mov"] += mm_mov
        t_quieto = time.time()
        _dormir(espera)
    raise Falla(f"no pudo dejar la caja en posición de agarre en {CFG['max_pulsos']} pulsos")


def _plan_corrido(ultimo, max_mm=40.0):
    """Plan de la última medición completa, corrido por lo que se movió el carro desde entonces (hacia adelante,
    la caja queda más atrás en X). None si no hay medición o el carro se movió demasiado."""
    if ultimo is None or abs(ultimo["mov"]) > max_mm:
        return None
    pl = ultimo["plan"]
    return dict(pl, x=round(pl["x"] + pl.get("mover_carro_mm", 0) - ultimo["mov"], 1), mover_carro_mm=0)


def _cortada(pose):
    """Cortada a los costados de la imagen (el carro lo puede arreglar). Si solo se sale por arriba (lejos del
    carro), el borde de abajo está entero y con las medidas de la caja alcanza para agarrarla."""
    return bool(pose.get("cortada_lado", pose.get("cortada")))


def _guardar_vel(v_adel, v_atras):
    CFG["mm_por_ms"] = round(v_atras, 3)
    if CFG["avance_linea"]:
        CFG["mm_por_ms_linea"] = round(v_adel, 3)
    else:
        CFG["mm_por_ms"] = round(v_adel, 3)


def _agarrar(d):
    V, ik = _ctx["V"], _ctx["ik"]
    x, y = round(d["x"], 1), round(d["y"], 1)
    z = round(float(d["z"] if d.get("z") is not None else V.CAL.get("z_agarre", 20)), 1)
    dz = _ctx["E"].valores.get("br_aprox_dz", 40)
    for pz, nombre in ((z + dz, "aproximación"), (z, "agarre")):
        _, err, _ = ik(x, y, pz)
        if err:
            raise Falla(f"la caja ({x:.0f}, {y:.0f}, {pz:.0f}) no está al alcance del brazo ({nombre}): {err}")
    _fase("agarrando la caja", f"X {x:.0f} · Y {y:.0f} · Z {z:.0f} mm")
    desde = _ultimo_id()
    cmd = {"c": "agarrar", "x": x, "y": y, "z": z}
    if d.get("grip") is not None:
        cmd["grip"] = d["grip"]
    if not _ctx["cmd_brazo"](cmd, qos=1):
        raise Falla("broker desconectado")
    claves = ("terminada", "abortada", "cancelada", "no entra", "servos apagados", "NEMA deshabilitado")
    ev = _esperar_evento(lambda e: e["o"] == "brazo" and e["x"].startswith("tarea 'agarrar'")
                         and any(c in e["x"] for c in claves), CFG["timeout_agarre_s"], desde)
    if ev is None:
        raise Falla(f"el brazo no terminó de agarrar en {CFG['timeout_agarre_s']} s")
    if "terminada" not in ev["x"]:
        raise Falla(f"brazo: {ev['x']}")


def _dejar():
    n = int(CFG["caja_n"])
    vals = _ctx["E"].valores
    for suf, nombre in (("a", "aproximación"), ("", "dejar")):
        px, py, pz = (vals.get(f"br_caja{n}_{suf}{e}") for e in "xyz")
        _, err, _ = _ctx["ik"](px, py, pz)
        if err:
            raise Falla(f"caja {n} del carro, punto de {nombre} ({px}, {py}, {pz}): {err}")
    _fase(f"dejando la caja en la caja {n} del carro")
    desde = _ultimo_id()
    if not _ctx["cmd_brazo"]({"c": "dejar", "n": n}, qos=1):
        raise Falla("broker desconectado")
    claves = ("terminada", "abortada", "cancelada", "no entra", "servos apagados", "NEMA deshabilitado")
    ev = _esperar_evento(lambda e: e["o"] == "brazo" and e["x"].startswith("tarea 'dejar en caja")
                         and any(c in e["x"] for c in claves), CFG["timeout_dejar_s"], desde)
    if ev is None:
        raise Falla(f"el brazo no terminó de dejar la caja en {CFG['timeout_dejar_s']} s")
    if "terminada" not in ev["x"]:
        raise Falla(f"brazo: {ev['x']}")


def _ir_a_marca_simple(qr_anterior, fase, que):
    """Línea simple hasta la próxima marca (sin pedir QR). 01/12: al perder la línea el carro retrocede y puede volver a
    pisar la marca anterior: si en esa marca la cámara ve el QR de la estación anterior, no es esta y sigue."""
    _fase(fase)
    for _ in range(4):
        t = _seguir_hasta_marca({"c": "linea"}, "MARCA (3 en negro)", True, que)
        if qr_anterior and _qr_visto(qr_anterior, t, 2.0):
            _log(f"frenó en la marca de '{qr_anterior}' (ya pasada): sigue hasta {que}")
            continue
        return
    raise Falla(f"no llegó a {que}: vuelve a frenar en la marca anterior")


def _estaciones():
    """Lista de estaciones de agarre: [{"n", "qr", "caja"}] (caja None = '-', no agarra nada)."""
    qrs = [p.strip() for p in str(CFG["posiciones"]).split(",") if p.strip()] or [""]
    cajas = [c.strip().lower() for c in str(CFG.get("cajas_pos", "")).split(",")]
    sin_lista = not any(cajas)
    out = []
    for i, qr in enumerate(qrs):
        c = cajas[i] if i < len(cajas) else ""
        if sin_lista:
            nombre = ""                                  # vacío = la caja activa en Visión (como antes)
        elif c in ("", "-", "ninguna", "ninguno", "no"):
            nombre = None
        else:
            nombre = c
        out.append({"n": i + 1, "qr": qr, "caja": nombre})
    return out


def _correr():
    kick = False
    try:
        _chequeos()
        _preparar_brazo()                                  # 09/12: servos + NEMA + home (0 del encoder) antes de mover el carro
        if CFG["kick_suave"]:
            _kick_suave(True)
            kick = True
        _set_obs(True)                                     # arranca siempre con los obstáculos activos
        ests = _estaciones()
        total = len(ests) + 2                              # + descarga + carga
        levantadas = 0
        for est in ests:
            i, qr = est["n"], est["qr"]
            _ctx["V"].CAL["qr_esperado"] = qr              # 01/12: así el robot recibe "posicion_correcta" con el QR de esta posición
            pasadas = tuple(e["qr"] for e in ests[:i - 1])   # 09/12: QR de las estaciones que ya pasó
            for intento in range(4):
                t_marca = _ir_a_marca(i, total, salir_de_marca=(i > 1 or intento > 0))
                try:
                    # en las posiciones sin caja ('-') un QR no leído no frena la misión: solo es una marca de paso
                    _leer_qr(t_marca, qr, pasadas, obligatorio=(CFG["qr_obligatorio"] and est["caja"] is not None))
                    break
                except MarcaVieja as mv:
                    _log(f"frenó en la marca de '{mv}' (ya pasada, la volvió a pisar al recuperar la línea): sigue")
            else:
                raise Falla(f"vuelve a frenar en una marca ya pasada y no llega a la de '{qr}'")
            if est["caja"] is None:
                _log(f"posición {i}: sin caja ('-'), no agarra nada · sigue a la próxima estación")
                continue
            if est["caja"]:
                err = _ctx["V"].seleccionar_caja(est["caja"])
                if err:
                    raise Falla(err)
                _log(f"caja esperada en la posición {i}: {est['caja']} {_ctx['V'].CAL['caja_dims']}")
            if CFG.get("enfocar_caja"):           # 06/12: siempre, y solo con distancias cercanas (la caja está a < ~35 cm del lente)
                _fase("enfocando la cámara sobre la tarima")
                if CFG.get("foco_fijo_m", 0) > 0 and _ctx["V"].FOCO.get("rango") and _ctx["V"].CAM.es_celular():
                    _ctx["V"]._pedir_foco(CFG["foco_fijo_m"])      # 06/12: enfoque fijo, sin barrido
                    _dormir(2.0)                                   # que el celular lo aplique
                    _log(f"enfoque fijo en {CFG['foco_fijo_m']:.2f} m")
                elif not _ctx["V"].enfocar(bloquear=True, n=8, dmax_tope=CFG["foco_dmax_m"]):
                    _log("el celular no deja controlar el enfoque: sigo con el que tiene")
            _set_lin_escala(CFG["lin_escala_busqueda"])   # 09/12: avance y retroceso de la búsqueda a la misma velocidad lenta
            try:
                if CFG.get("avance_qr_ms", 0) > 0:               # 11/12: avance por tiempo (como pidió Lucas: ~1 s)
                    _fase("avanzando después del QR", f"{CFG['avance_qr_ms']:.0f} ms")
                    _avance_linea(int(CFG["avance_qr_ms"]))
                    _dormir(CFG["espera_ms"] / 1000.0)
                elif CFG.get("avance_qr_mm", 0) > 0:
                    _avanzar_tras_qr(CFG["avance_qr_mm"])
                d = _buscar_caja_2d() if _ctx["V"].es_2d() else _buscar_caja()
            finally:
                _set_lin_escala(_lin_escala_normal())
            _agarrar(d)
            if CFG["dejar"]:
                _dejar()
            levantadas += 1
            _log(f"posición {i}/{len(ests)} lista")
        # 09/12: 4ª estación = descarga (marca siguiente a la última posición), 5ª = zona de carga de batería
        n_desc = len(ests) + 1
        _ir_a_marca_simple(ests[-1]["qr"], f"estación {n_desc}/{total} · yendo a la marca de descarga", "la marca de descarga")
        _fase(f"estación {n_desc}/{total} · descarga", f"quieta {CFG['descarga_s']} s")
        _dormir(float(CFG["descarga_s"]))
        _set_obs(False)                                    # 11/12: rumbo al tótem de carga no se esquiva nada
        _ir_a_marca_simple("", f"estación {total}/{total} · yendo a la zona de carga", "la zona de carga")
        if CFG["avance_carga_mm"] > 0:
            _fase("contacto con el tótem de carga", f"avanza {CFG['avance_carga_mm']:.0f} mm")
            _avance_linea(int(CFG["avance_carga_mm"] / max(0.01, CFG["mm_por_ms_linea"] * _lin_escala_normal() / max(1.0, float(CFG["lin_escala_busqueda"])))))
        dur = time.time() - EST["inicio"]
        _fase("terminada", f"{levantadas} caja(s) levantadas, descargadas y robot en la zona de carga en {dur:.0f} s")
    except Abortada:
        _ctx["publicar"](_ctx["T_CMD"], {"c": "stop"}, qos=1)
        _fase("abortada", "STOP")
    except Falla as f:
        _ctx["publicar"](_ctx["T_CMD"], {"c": "stop"}, qos=1)
        _fase("falló", str(f))
    except Exception as ex:              # error de programación: frenar igual
        _ctx["publicar"](_ctx["T_CMD"], {"c": "stop"}, qos=1)
        _fase("falló", f"error interno: {ex!r}")
    finally:
        try:
            _ctx["publicar"](_ctx["T_CONFIG"], {"set": {"lin_escala": _lin_escala_normal()}}, qos=1)
        except Exception:
            pass
        if kick:
            _kick_suave(False)
        try:
            _ctx["publicar"](_ctx["T_CONFIG"], {"set": {"obs_activo": 1}}, qos=1)   # siempre vuelve a activar los obstáculos
        except Exception:
            pass
        EST["activa"] = False


# ------------------------------------------------------------ API
def iniciar():
    if EST["activa"]:
        return False, "ya hay una misión en curso"
    _abort.clear()
    EST.update(activa=True, fase="iniciando", detalle="", log=[], inicio=time.time())
    _hilo["t"] = threading.Thread(target=_correr, daemon=True)
    _hilo["t"].start()
    return True, None


def abortar():
    if EST["activa"]:
        _abort.set()


def registrar(app, E, publicar, cmd_brazo, ik, vision, T_CMD, T_CONFIG):
    from flask import jsonify, request
    _ctx.update(E=E, publicar=publicar, cmd_brazo=cmd_brazo, ik=ik, V=vision, T_CMD=T_CMD, T_CONFIG=T_CONFIG)
    cargar()

    @app.route("/api/mision", methods=["GET", "POST"])
    def api_mision():
        if request.method == "POST":
            b = request.get_json(force=True) or {}
            acc = b.get("accion")
            if acc == "iniciar":
                ok, err = iniciar()
                if not ok:
                    return jsonify({"ok": False, "error": err})
            elif acc == "abortar":
                abortar()
            elif acc == "config":
                try:
                    for k, v in (b.get("cfg") or {}).items():
                        if k in DEFAULT:
                            CFG[k] = type(DEFAULT[k])(v)
                    guardar()
                except (TypeError, ValueError) as ex:
                    return jsonify({"ok": False, "error": f"valor inválido: {ex}"})
            else:
                return jsonify({"ok": False, "error": "acción desconocida"}), 400
        return jsonify({"ok": True, "estado": EST, "cfg": CFG})
