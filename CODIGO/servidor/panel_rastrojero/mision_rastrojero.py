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
Después de la última posición, el carro sigue la línea (modo simple) hasta la marca final y frena.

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
    "posiciones": "POS1",  # QR de cada posición, en orden, separados por coma (ej. "POS1,POS2")
    "enfocar_caja": True,  # antes de buscar la caja en cada posición, enfocar la cámara (barrido, ~10 s)
    "cajas_pos": "",       # caja que hay en cada posición (perfiles de Visión), en el mismo orden (ej. "amarilla,gotas"); vacío = la activa
    "dejar": True,         # después de agarrar, dejarla en la caja del carro
    "caja_n": 1,           # qué posición de caja usar para dejar (br_cajaN_* en Parámetros → Brazo · tareas)
    "timeout_dejar_s": 60,
    "avance_qr_mm": 100,   # 01/12: con el QR leído, avanzar esto por la línea antes de buscar (la caja siempre está más adelante del QR)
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
    if not bt.get("sv"):
        raise Falla("los servos del brazo no están energizados (pestaña Brazo → Energizar servos)")
    if not bt.get("mot"):
        raise Falla("el NEMA no está habilitado (pestaña Brazo → Habilitar NEMA)")
    fr, t, err = V.CAM.ultimo()
    if fr is None or ahora - t > 3:
        raise Falla(f"la cámara no está mandando imagen ({err})")
    if not V.CAL.get("modelo"):
        raise Falla("la cámara no está calibrada (Visión → Calibrar)")
    if not V.CAL.get("color"):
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


def _leer_qr(t_marca, esp, anterior=""):
    E, V = _ctx["E"], _ctx["V"]
    _fase(f"leyendo el QR (se espera '{esp}')" if esp else "leyendo el QR")
    esp = (esp or "").strip()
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
        if CFG["qr_obligatorio"]:
            raise Falla(f"no se leyó ningún QR en {limite:.0f} s (¿está el QR frente a la cámara?)")
        _log("sin QR, sigue igual (QR obligatorio desactivado)")
        return
    if anterior and texto == anterior and texto != esp:
        raise MarcaVieja()
    if esp and texto != esp:
        if CFG["qr_obligatorio"]:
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
        _pulso("adelante", int(mm / v), CFG["vel"])
    _dormir(CFG["espera_ms"] / 1000.0)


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
    _dormir(espera)
    for i in range(CFG["max_pulsos"] + 1):
        fr, _ = _cuadro_nuevo(time.time())
        pose, plan, err = V.analizar_caja(fr)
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
            elif _cortada(pose):                      # se ve solo una parte: traerla al centro de la imagen (no se agarra así)
                uc, vc = np.array(pose["esquinas_px"]).mean(axis=0)
                x_medio = V.pix_a_xy(V.CAL["modelo"], fr.shape[1] / 2, vc)[0]
                direc = "adelante" if pose["centro"][0] > x_medio else "atras"
                ms = max(CFG["pulso_min_ms"], min(CFG["paso_max_mm"], abs(pose["centro"][0] - x_medio)) / vel_de(direc))
            else:
                raise Falla(plan["motivo"])
            previo = (pose["centro"][0], direc, ms)
            _log(f"la veo: centro X {pose['centro'][0]:.0f} Y {pose['centro'][1]:.0f} · {pose['apoyo']} · "
                 f"{'cortada · ' if _cortada(pose) else ''}confianza {pose.get('confianza', 0):.2f} → {direc} {ms:.0f} ms")
        else:
            _detalle(f"no se ve la caja ({err})")
            if visto:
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
            else:                                          # todavía no la ve: avanza de a "Pulso ms"
                direc, ms = "adelante", CFG["pulso_ms"]
            previo = None
        if i == CFG["max_pulsos"]:
            break
        if direc == "adelante" and CFG["avance_linea"]:
            _avance_linea(ms)
        else:
            _pulso(direc, ms, CFG["vel"])
        mm_mov = ms * vel_de(direc) * (1 if direc == "adelante" else -1)       # mm estimados
        desde_visto += mm_mov
        if ultimo is not None:
            ultimo["mov"] += mm_mov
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


def _ir_al_final(qr_anterior=""):
    _fase("llevando la carga hasta la marca final")
    for _ in range(4):
        t = _seguir_hasta_marca({"c": "linea"}, "MARCA (3 en negro)", True, "la marca final")
        # 01/12: al perder la línea el carro retrocede y puede volver a pisar la marca de la última tarima:
        # si en esa marca la cámara ve el QR de la última posición, no es la final y sigue
        if qr_anterior and _qr_visto(qr_anterior, t, 2.0):
            _log(f"frenó en la marca de '{qr_anterior}' (ya pasada): sigue hasta la final")
            continue
        return
    raise Falla("no llegó a la marca final: vuelve a frenar en la marca de la última tarima")


def _correr():
    try:
        _chequeos()
        posiciones = [p.strip() for p in str(CFG["posiciones"]).split(",") if p.strip()] or [""]
        for i, qr in enumerate(posiciones, start=1):
            _ctx["V"].CAL["qr_esperado"] = qr        # 01/12: así el robot recibe "posicion_correcta" con el QR de esta posición
            anterior = posiciones[i - 2] if i > 1 else ""
            for intento in range(4):
                t_marca = _ir_a_marca(i, len(posiciones), salir_de_marca=(i > 1 or intento > 0))
                try:
                    _leer_qr(t_marca, qr, anterior)
                    break
                except MarcaVieja:
                    _log(f"frenó en la marca de '{anterior}' (ya pasada, la volvió a pisar al recuperar la línea): sigue")
            else:
                raise Falla(f"vuelve a frenar en la marca de '{anterior}' y no llega a la de '{qr}'")
            cajas = [c.strip() for c in str(CFG.get("cajas_pos", "")).split(",") if c.strip()]
            if cajas:
                nombre = cajas[min(i, len(cajas)) - 1]
                err = _ctx["V"].seleccionar_caja(nombre)
                if err:
                    raise Falla(err)
                _log(f"caja esperada en la posición {i}: {nombre} {_ctx['V'].CAL['caja_dims']}")
            if CFG.get("enfocar_caja") and not EST.get("enfocado"):
                _fase("enfocando la cámara sobre la tarima")
                if not _ctx["V"].enfocar(bloquear=True, n=8, dmax_tope=1.0):
                    _log("el celular no deja controlar el enfoque: sigo con el que tiene")
            if CFG.get("avance_qr_mm", 0) > 0:
                _avanzar_tras_qr(CFG["avance_qr_mm"])
            d = _buscar_caja_2d() if _ctx["V"].es_2d() else _buscar_caja()
            _agarrar(d)
            if CFG["dejar"]:
                _dejar()
            _log(f"posición {i}/{len(posiciones)} lista")
        _ir_al_final(posiciones[-1])
        dur = time.time() - EST["inicio"]
        _fase("terminada", f"{len(posiciones)} caja(s) levantadas y llevadas hasta la marca final en {dur:.0f} s")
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
