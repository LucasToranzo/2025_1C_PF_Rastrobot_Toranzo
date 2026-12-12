# -*- coding: utf-8 -*-
"""
panel_local.py - Panel del Rastrojero con broker MQTT local (Mosquitto en esta PC)
---------------------------------------------------------------------------------
Ejecuta el panel original (panel_rastrojero.py) sin modificar ninguno de sus archivos:
  - reemplaza el módulo credenciales por la configuración del broker local,
  - desactiva TLS (Mosquitto local escucha en el puerto 1883 sin cifrado),
  - conecta el cliente MQTT del panel a 127.0.0.1:1883.
Usa los mismos templates, parámetros (params_rastrojero.json), calibración de visión
y configuración de misión que la carpeta del panel original.

Requisitos: los mismos del panel original (flask, paho-mqtt>=2, opencv-python, numpy)
            + Mosquitto corriendo en esta PC (iniciar_broker.bat).

Uso:  python panel_local.py               busca la carpeta del panel en ..\\Panel_Rastrojero
      python panel_local.py <carpeta>     carpeta que contiene panel_rastrojero.py
"""

import os
import socket
import sys
import types

# ============================================================
# BROKER LOCAL
# ============================================================
BROKER_HOST = "127.0.0.1"   # Mosquitto corre en la misma PC que el panel
BROKER_PORT = 1883
BROKER_USER = "panel"       # con allow_anonymous true, Mosquitto acepta cualquier usuario/clave
BROKER_PASS = "local"

AQUI = os.path.dirname(os.path.abspath(__file__))
CARPETAS_PANEL = [
    os.path.join(AQUI, "..", "Panel_Rastrojero"),   # OneDrive: Python\Panel_Rastrojero
    os.path.join(AQUI, "..", "panel_rastrojero"),   # repo: CODIGO\servidor\panel_rastrojero
]


def buscar_panel():
    candidatas = [sys.argv[1]] if len(sys.argv) > 1 else CARPETAS_PANEL
    for c in candidatas:
        c = os.path.abspath(c)
        if os.path.isfile(os.path.join(c, "panel_rastrojero.py")):
            return c
    print("[panel_local] No se encontró panel_rastrojero.py en:")
    for c in candidatas:
        print("   ", os.path.abspath(c))
    sys.exit(1)


def broker_responde():
    try:
        socket.create_connection((BROKER_HOST, BROKER_PORT), timeout=1).close()
        return True
    except OSError:
        return False


def ips_locales():
    ips = set()
    try:
        ips.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except OSError:
        pass
    try:  # IP de la interfaz con ruta por defecto (no envía paquetes)
        so = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        so.connect(("8.8.8.8", 80))
        ips.add(so.getsockname()[0])
        so.close()
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def main():
    carpeta = buscar_panel()
    sys.path.insert(0, carpeta)

    # Credenciales del broker local en lugar de credenciales.py (HiveMQ)
    cred = types.ModuleType("credenciales")
    cred.MQTT_HOST, cred.MQTT_PORT = BROKER_HOST, BROKER_PORT
    cred.MQTT_USER, cred.MQTT_PASS = BROKER_USER, BROKER_PASS
    sys.modules["credenciales"] = cred

    # Sin TLS: el panel original llama a cliente.tls_set() al importarse
    import paho.mqtt.client as mqtt
    mqtt.Client.tls_set = lambda self, *a, **k: None

    import panel_rastrojero as P

    print("=" * 64)
    print(f" PANEL LOCAL  (panel original en: {carpeta})")
    print(f" Broker MQTT: {BROKER_HOST}:{BROKER_PORT}  (sin TLS)")
    if not broker_responde():
        print(" ATENCIÓN: no hay broker escuchando en el puerto 1883.")
        print("           Ejecutar iniciar_broker.bat (el panel reintenta solo).")
    ips = ips_locales()
    print(f" IP de esta PC para MQTT_HOST de los ESP32: {', '.join(ips) or '(sin red)'}")
    print(f" Panel:  http://localhost:{P.PUERTO_WEB}")
    for ip in ips:
        print(f"         http://{ip}:{P.PUERTO_WEB}      cámara: http://{ip}:{P.PUERTO_WEB}/cam")
    print("=" * 64)

    P.cargar_params()
    P.cliente.connect_async(BROKER_HOST, BROKER_PORT, keepalive=30)
    P.cliente.loop_start()
    P.app.run(host="0.0.0.0", port=P.PUERTO_WEB, debug=False, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
