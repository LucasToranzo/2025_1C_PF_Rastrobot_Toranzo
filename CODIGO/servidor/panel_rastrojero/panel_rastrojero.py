# -*- coding: utf-8 -*-
"""
panel_rastrojero.py  -  Panel de pruebas y calibración del Rastrojero
---------------------------------------------------------------------
Servidor Flask + MQTT (HiveMQ Cloud). Reemplaza el control directo por MQTT:
todo se maneja desde el navegador en http://<IP-de-la-PC>:5000

Firmware que lo acompaña:  Rastrojero_Pruebas.ino  (+ config_rastrojero.h)

Protocolo MQTT (ver también el .ino):
  robot/cmd                  servidor -> chasis   {"c":"mover","dir":"adelante","ms":0} ...
  robot/config               servidor -> chasis   {"set":{param:valor,...}} | {"get":1}
  robot/config/actual        chasis  -> servidor  {"p":{param:valor,...}}
  robot/telemetria           chasis  -> servidor  {"m":"LINEA","s":"SIGUIENDO","ir":"0110",...}
  robot/evento               chasis  -> servidor  texto
  robot/sensado              chasis  -> servidor  {"a":angulo,"d":cm}
  robot/qr_solicitud         chasis  -> (server/celular)
  robot/qr_confirmacion      (server/celular) -> chasis {"resultado":"posicion_correcta"}
  robot/brazo/cmd            servidor -> brazo    {"c":"articular",...} {"c":"xyz",...} {"c":"jog",...} ...
  robot/brazo/config         servidor -> brazo    {"set":{param:valor,...}} | {"get":1}
  robot/brazo/config/actual  brazo   -> servidor  {"p":{param:valor,...}}
  robot/brazo/telemetria     brazo   -> servidor  {"mot":1,"enc":12.3,"b":12.1,"h":90,...}
  robot/brazo_estado         brazo   -> servidor  texto (eventos)

Firmware del brazo: Control_Brazo_ESP32.ino (+ config_brazo.h)

Requisitos:  pip install flask paho-mqtt
Uso:         python panel_rastrojero.py
"""

import json
import math
import os
import random
import shutil
import ssl
import threading
import time
from collections import deque
from datetime import datetime

from flask import Flask, Response, jsonify, render_template, request
import paho.mqtt.client as mqtt

# ============================================================
# CONFIGURACIÓN
# ============================================================
from credenciales import MQTT_HOST, MQTT_PORT, MQTT_USER, MQTT_PASS  # claves fuera de GitHub

PUERTO_WEB = 5000
TIMEOUT_ROBOT_S = 3.0          # sin telemetría por más de esto = robot offline

T_CMD = "robot/cmd"
T_CONFIG = "robot/config"
T_CONFIG_ACTUAL = "robot/config/actual"
T_TELEMETRIA = "robot/telemetria"
T_EVENTO = "robot/evento"
T_SENSADO = "robot/sensado"
T_QR_PEDIR = "robot/qr_solicitud"
T_QR_RESP = "robot/qr_confirmacion"
T_BRAZO_CMD = "robot/brazo/cmd"
T_BRAZO_ESTADO = "robot/brazo_estado"
T_BRAZO_CONFIG = "robot/brazo/config"
T_BRAZO_CONFIG_ACTUAL = "robot/brazo/config/actual"
T_BRAZO_TEL = "robot/brazo/telemetria"
T_ESTADO_LEGACY = "robot/estado"

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
ARCHIVO_PARAMS = os.path.join(BASE_DIR, "params_rastrojero.json")
DIR_HISTORIAL = os.path.join(BASE_DIR, "historial_params")

# ============================================================
# PARÁMETROS DEL CHASIS  (el orden y los nombres DEBEN coincidir con
# config_rastrojero.h; ese archivo se genera desde acá con "Exportar")
# tipo: int | bool | sel     ops: opciones para sel  {valor: texto}
# ============================================================
def _p(k, grupo, label, default, mn=0, mx=255, tipo="int", unidad="", ayuda="", ops=None):
    return {"k": k, "grupo": grupo, "label": label, "def": default, "min": mn, "max": mx,
            "tipo": tipo, "unidad": unidad, "ayuda": ayuda, "ops": ops or {}}

CANALES = {"1": "1 · Driver izq OUT1-2", "2": "2 · Driver izq OUT3-4",
           "3": "3 · Driver der OUT1-2", "4": "4 · Driver der OUT3-4"}

PARAMS_CHASIS = [
    # --- mapeo de ruedas -------------------------------------------------
    _p("ch_DI", "mapeo", "Canal · Delantera izq", 2, 1, 4, "sel", ops=CANALES),
    _p("ch_TI", "mapeo", "Canal · Trasera izq", 1, 1, 4, "sel", ops=CANALES),
    _p("ch_DD", "mapeo", "Canal · Delantera der", 3, 1, 4, "sel", ops=CANALES),
    _p("ch_TD", "mapeo", "Canal · Trasera der", 4, 1, 4, "sel", ops=CANALES),
    _p("inv_DI", "mapeo", "Invertir · Delantera izq", 1, 0, 1, "bool"),
    _p("inv_TI", "mapeo", "Invertir · Trasera izq", 0, 0, 1, "bool"),
    _p("inv_DD", "mapeo", "Invertir · Delantera der", 0, 0, 1, "bool"),
    _p("inv_TD", "mapeo", "Invertir · Trasera der", 1, 0, 1, "bool"),
    # --- PWM por movimiento ------------------------------------------------
    _p("av_DI", "traccion", "Avance · DI", 150, unidad="PWM"),
    _p("av_TI", "traccion", "Avance · TI", 150, unidad="PWM"),
    _p("av_DD", "traccion", "Avance · DD", 150, unidad="PWM"),
    _p("av_TD", "traccion", "Avance · TD", 150, unidad="PWM"),
    _p("gi_DI", "giro", "Giro · DI", 230, unidad="PWM"),
    _p("gi_TI", "giro", "Giro · TI", 230, unidad="PWM"),
    _p("gi_DD", "giro", "Giro · DD", 230, unidad="PWM"),
    _p("gi_TD", "giro", "Giro · TD", 210, unidad="PWM"),
    _p("la_DI", "lateral", "Lateral · DI", 200, unidad="PWM"),
    _p("la_TI", "lateral", "Lateral · TI", 200, unidad="PWM"),
    _p("la_DD", "lateral", "Lateral · DD", 200, unidad="PWM"),
    _p("la_TD", "lateral", "Lateral · TD", 200, unidad="PWM"),
    _p("lat_inv", "lateral", "Invertir sentido lateral", 0, 0, 1, "bool",
       ayuda="Si 'Lateral der' se va a la izquierda, activar."),
    # --- arranque / seguridad -----------------------------------------------
    _p("kick_duty", "arranque", "Impulso de arranque", 255, unidad="PWM"),
    _p("kick_ms", "arranque", "Duración del impulso", 100, 0, 1000, unidad="ms"),
    _p("kick_paso", "arranque", "Escalonado entre ruedas", 40, 0, 200, unidad="ms",
       ayuda="Arranca las ruedas de a una para no disparar el BMS."),
    _p("failsafe_ms", "arranque", "Failsafe manual", 1000, 300, 5000, unidad="ms",
       ayuda="En modo 'mantener', si no llegan comandos en este tiempo, frena."),
    # --- seguimiento de línea ------------------------------------------------
    _p("lin_escala", "linea", "Velocidad avance (% de PWM avance)", 100, 10, 150, unidad="%"),
    _p("lin_giro_escala", "linea", "Velocidad corrección (% de PWM giro/lateral)", 100, 10, 150, unidad="%"),
    _p("lin_corr", "linea", "Tipo de corrección", 0, 0, 1, "sel", ops={"0": "Girando", "1": "Lateral (mecanum)"}),
    _p("lin_t_avance", "linea", "Pulso de avance (sin uso: avance continuo)", 60, 5, 1000, unidad="ms"),
    _p("lin_t_suave", "linea", "Pulso de giro (sin uso: corrección continua)", 40, 5, 1000, unidad="ms"),
    _p("lin_t_media", "linea", "Corrección media (sin uso con 3 IR)", 80, 5, 1000, unidad="ms"),
    _p("lin_t_fuerte", "linea", "Corrección fuerte (sin uso con 3 IR)", 140, 5, 1000, unidad="ms"),
    _p("lin_pausa", "linea", "Pausa entre pulsos", 30, 0, 500, unidad="ms"),
    _p("lin_kick_ms", "linea", "Impulso de arranque en pulsos de avance", 40, 0, 500, unidad="ms",
       ayuda="Solo en avance/retroceso. Los giros de corrección y de búsqueda no llevan impulso."),
    _p("lin_kick_paso", "linea", "Escalonado en cada pulso", 15, 0, 200, unidad="ms"),
    _p("lin_kick_duty", "linea", "Fuerza del impulso en pulsos de avance", 200, 0, 255, unidad="PWM",
       ayuda="Bajarlo reduce el calentamiento de los motores. Las ruedas con PWM mayor arrancan a su propio PWM."),
    _p("lin_t_busqueda", "linea", "Búsqueda: giro base (cada giro crece)", 150, 10, 1000, unidad="ms",
       ayuda="Gira sensando todo el tiempo y corta apenas un IR ve la línea. Giros de T, 2T, 3T... alternando lados."),
    _p("lin_t_atras", "linea", "Retroceso al perder la línea (un toque)", 80, 0, 1000, unidad="ms"),
    _p("bus_prior", "linea", "Prioridad al buscar la línea", 1, 0, 2, "sel",
       ops={"0": "Último lado visto", "1": "Derecha primero", "2": "Izquierda primero"}),
    _p("lin_t_perdida", "linea", "Línea perdida: 3 en blanco sostenido", 60, 0, 1000, unidad="ms",
       ayuda="Si los 3 IR leen blanco menos que esto (parpadeo del centro), sigue como venía. Más = tolera más parpadeo."),
    _p("lin_timeout", "linea", "Timeout línea perdida (busca hasta este tiempo)", 20000, 500, 60000, unidad="ms"),
    _p("lin_marca", "linea", "Detenerse en marca (los 3 en negro)", 1, 0, 1, "bool"),
    _p("marca_t_conf", "linea", "Marca: 3 en negro sostenido", 40, 0, 500, unidad="ms",
       ayuda="Los 3 IR en negro durante este tiempo = marca (frena). Filtra lecturas sueltas."),
    _p("ir_negro", "ir", "Nivel que significa negro", 1, 0, 1, "sel", ops={"1": "HIGH = negro", "0": "LOW = negro"}),
    _p("ir_espejo", "ir", "Espejar sensores (izq <-> der)", 0, 0, 1, "bool"),
    # --- objetos ----------------------------------------------------------------
    _p("dist_obs", "objetos", "Distancia de obstáculo", 25, 5, 150, unidad="cm"),
    _p("obs_accion", "objetos", "Al detectar obstáculo", 1, 0, 1, "sel", ops={"0": "Detener y esperar", "1": "Esquivar"}),
    _p("obs_confirma", "objetos", "Lecturas seguidas para confirmar obstáculo", 2, 1, 10,
       ayuda="Lecturas consecutivas del HC por debajo de la distancia antes de frenar (filtra ecos sueltos)."),
    _p("obs_activo", "objetos", "Detectar obstáculos", 1, 0, 1, "bool",
       ayuda="Desactivado = el carro ignora el ultrasonido (no frena ni esquiva). La misión lo apaga sola rumbo al tótem de carga."),
    _p("obs_t_libre", "objetos", "Tiempo despejado para reanudar (modo esperar)", 1000, 100, 10000, unidad="ms"),
    _p("qr_timeout", "objetos", "Espera de QR en marca (0 = sin límite)", 8000, 0, 60000, unidad="ms"),
    _p("marca_espera", "objetos", "Espera tras QR (0 = botón Continuar)", 1500, 0, 60000, unidad="ms"),
    _p("marca_t_salida", "objetos", "Avance para salir de la marca", 300, 0, 3000, unidad="ms"),
    # --- esquive (por la izquierda, en 5 fases) -----------------------------------
    _p("esq_t_giro", "esquive", "1 · Giro 45° izq al empezar", 700, 0, 5000, unidad="ms",
       ayuda="Ajustar hasta que el giro dé 45°."),
    _p("esq_t_giro_d", "esquive", "3 · Giro 45° der para quedar paralelo", 1000, 0, 5000, unidad="ms",
       ayuda="Aparte del giro izq porque a la derecha rinde menos. Ajustar hasta que quede paralelo a la línea."),
    _p("esq_t_avance", "esquive", "2 · Avance en diagonal (se aleja de la línea)", 500, 0, 8000, unidad="ms"),
    _p("esq_vel_lenta", "esquive", "4 · Velocidad del tramo paralelo", 70, 20, 100, unidad="%",
       ayuda="% del PWM de avance mientras pasa al costado del objeto."),
    _p("esq_margen", "esquive", "4 · Margen para 'ver' el objeto a la derecha", 10, 0, 100, unidad="cm",
       ayuda="Lo ve si mide menos que Distancia de obstáculo + este margen."),
    _p("esq_t_libre", "esquive", "4 · Avance extra tras dejar de ver el objeto", 400, 0, 5000, unidad="ms",
       ayuda="Cuando el HC deja de ver el objeto, sigue este tiempo antes de girar (que pase la cola del carro)."),
    _p("esq_t_min_par", "esquive", "4 · Tramo paralelo mínimo", 300, 0, 10000, unidad="ms"),
    _p("esq_t_max_par", "esquive", "4 · Tramo paralelo máximo (si no termina, frena)", 10000, 1000, 30000, unidad="ms"),
    _p("esq_t_vuelta", "esquive", "5 · Giro der hacia la línea", 700, 0, 5000, unidad="ms"),
    _p("esq_vel_vuelta", "esquive", "5 · Velocidad al buscar y cruzar la línea", 45, 20, 100, unidad="%",
       ayuda="% del PWM de avance. Más bajo = no se pasa de la línea al volver. Si lo bajás, subí el avance máximo."),
    _p("esq_t_buscar", "esquive", "5 · Avance máximo buscando la línea", 6000, 0, 15000, unidad="ms"),
    _p("esq_t_cruce", "esquive", "5 · Tope para cruzar la línea antes de alinear", 3000, 0, 8000, unidad="ms"),
    _p("esq_ignora_marca", "esquive", "5 · Ignorar marcas después de esquivar", 3000, 0, 10000, unidad="ms",
       ayuda="Tras volver a la línea, durante este tiempo los 3 IR en negro no cuentan como marca."),
    _p("esq_pausa", "esquive", "Pausa entre fases", 150, 0, 2000, unidad="ms"),
    # --- servo + ultrasonido -----------------------------------------------------
    _p("sv_centro", "servo", "Servo centro", 90, 0, 180, unidad="°"),
    _p("sv_der", "servo", "Servo límite derecho", 20, 0, 180, unidad="°"),
    _p("sv_izq", "servo", "Servo límite izquierdo", 150, 0, 180, unidad="°"),
    _p("sv_paso", "servo", "Paso del barrido", 5, 1, 30, unidad="°"),
    _p("sv_t_paso", "servo", "Espera por paso", 150, 30, 1000, unidad="ms"),
    _p("sv_t_mover", "servo", "Tiempo para llegar (movimiento largo)", 400, 50, 2000, unidad="ms"),
    _p("us_periodo", "servo", "Período de medición", 100, 40, 1000, unidad="ms"),
    _p("us_muestras", "servo", "Muestras por medición (mínimo)", 2, 1, 5),
]

# Brazo (deben coincidir con config_brazo.h -> se genera desde acá con "Exportar")
# Origen: el cero de Z (hoy la superficie de las tarimas, 120 mm sobre el piso real), debajo del
# eje del NEMA. X = base en 0°, Y = base a +90° (izquierda del robot), Z hacia arriba. Todo en mm.
PARAMS_BRAZO = [
    # --- geometría (MEDIR y completar) ------------------------------------------
    _p("br_h_suelo", "brazo_geo", "Cero de Z → base del NEMA", 150, 0, 400, unidad="mm",
       ayuda="Altura desde el cero de Z (superficie de las tarimas) hasta la cara inferior del NEMA. "
             "Si el cero fuera el piso real, sumarle la altura de la tarima."),
    _p("br_h_nema", "brazo_geo", "Base NEMA → cara de apoyo del brazo", 50, 0, 200, unidad="mm",
       ayuda="Alto del NEMA + acople/plato, hasta donde arranca la pieza del brazo."),
    _p("br_dx_hombro", "brazo_geo", "Eje NEMA → eje hombro (horizontal, X)", 20, -150, 150, unidad="mm",
       ayuda="Distancia horizontal desde el eje del NEMA hasta el eje del servo del hombro."),
    _p("br_dz_hombro", "brazo_geo", "Cara de apoyo → eje hombro (vertical, Z)", 40, -100, 200, unidad="mm",
       ayuda="Distancia vertical desde donde termina el NEMA hasta el eje del servo del hombro."),
    _p("br_eslabon1", "brazo_geo", "Eslabón 1: eje hombro → eje codo", 140, 20, 400, unidad="mm"),
    _p("br_eslabon2", "brazo_geo", "Eslabón 2: eje codo → punto de agarre", 140, 20, 400, unidad="mm",
       ayuda="Hasta el centro de la pinza (donde queda el objeto agarrado)."),
    _p("br_dy_pinza", "brazo_geo", "Corrimiento lateral de la pinza", 0, -60, 60, unidad="mm",
       ayuda="Cuánto queda el punto de agarre corrido de costado respecto del eje del NEMA. "
             "Con la base en 0°: + = hacia la izquierda del robot (+Y), − = hacia la derecha. "
             "La cinemática lo compensa girando la base."),
    _p("br_codo_arriba", "brazo_geo", "Solución de la cinemática", 1, 0, 1, "sel",
       ops={"1": "Codo arriba", "0": "Codo abajo"}),
    _p("br_alcance", "brazo_geo", "Cómo llega al punto", 3, 0, 3, "sel",
       ops={"0": "Auto: de frente, si no llega por atrás", "3": "Auto: por atrás, si no llega de frente", "1": "Solo de frente", "2": "Solo por atrás (base girada 180°)"},
       ayuda="De frente: la base mira al punto y el brazo se estira hacia adelante. Por atrás: la base mira "
             "al lado opuesto (180°) y el brazo se estira hacia atrás, aprovechando el otro lado del recorrido "
             "del codo. En Auto se usa la primera opción que entra en los límites."),
    # --- NEMA y encoder -----------------------------------------------------------
    _p("br_pasos_vuelta", "brazo_nema", "Pasos por vuelta del NEMA", 200, 1, 400,
       ayuda="200 para motores de 1,8°, 400 para 0,9°."),
    _p("br_micro", "brazo_nema", "Microstepping (MS1/MS2/MS3)", 8, 1, 16, "sel",
       ops={"1": "1 (paso completo)", "2": "1/2", "4": "1/4", "8": "1/8", "16": "1/16"}),
    _p("br_rel_x100", "brazo_nema", "Relación de transmisión ×100", 100, 10, 2000,
       ayuda="Direct drive = 100. Con reducción 3:1 sería 300."),
    _p("br_mot_inv", "brazo_nema", "Invertir sentido del NEMA", 0, 0, 1, "bool",
       ayuda="Jog + tiene que girar ANTIHORARIO visto desde arriba."),
    _p("br_vel_base", "brazo_nema", "Velocidad de la base", 45, 1, 360, unidad="°/s"),
    _p("br_acc_base", "brazo_nema", "Aceleración de la base", 90, 1, 1000, unidad="°/s²"),
    _p("br_base_min", "brazo_nema", "Base mínimo (horario, −)", -180, -180, 180, unidad="°",
       ayuda="Lado horario (−): la base puede girar hasta acá. Para ir a la derecha o a la caja de atrás siempre gira en sentido horario."),
    _p("br_base_max", "brazo_nema", "Base máximo (antihorario, + · tope por cables)", 72, -180, 73, unidad="°",
       ayuda="TOPE DE SEGURIDAD: antihorario (+) nunca más de 73° porque tironea los cables del NEMA. "
             "El panel no deja pasar de 73 y el firmware tampoco (ni con 'libre')."),
    _p("br_enc_cero", "brazo_nema", "Cero del encoder (raw 0-4095)", 0, 0, 4095,
       ayuda="Se carga solo con el botón 'Fijar cero del encoder acá'."),
    _p("br_enc_inv", "brazo_nema", "Invertir sentido del encoder", 0, 0, 1, "bool",
       ayuda="Si la prueba dice 'cuenta al revés', activarlo."),
    _p("br_lazo", "brazo_nema", "Corregir con el encoder al llegar (lazo cerrado)", 1, 0, 1, "bool"),
    _p("br_tol_x10", "brazo_nema", "Tolerancia del lazo (décimas de grado)", 5, 1, 50,
       ayuda="5 = 0,5°. Si el error es menor, no corrige."),
    _p("br_apagar_reposo", "brazo_nema", "Apagar bobinas al terminar cada movimiento", 0, 0, 1, "bool",
       ayuda="Menos calor y consumo. Al volver a mover se re-sincroniza con el encoder."),
    # --- servos ----------------------------------------------------------------------
    _p("br_hom_cero", "brazo_servo", "Hombro: servo con eslabón 1 HORIZONTAL", 90, -90, 270, unidad="°",
       ayuda="Mové el slider del hombro hasta que el eslabón 1 quede horizontal y tocá 'Hombro horizontal = actual'."),
    _p("br_hom_inv", "brazo_servo", "Hombro: invertir", 0, 0, 1, "bool",
       ayuda="Activar si al SUBIR el eslabón 1 el número del servo BAJA."),
    _p("br_codo_cero", "brazo_servo", "Codo: servo con eslabón 2 ALINEADO al 1", 90, -90, 270, unidad="°",
       ayuda="Con el codo recto (eslabón 2 en línea con el 1)."),
    _p("br_codo_inv", "brazo_servo", "Codo: invertir", 0, 0, 1, "bool",
       ayuda="Activar si al doblar el codo hacia ARRIBA el número del servo BAJA."),
    _p("br_hom_r90", "brazo_servo", "Hombro: grados de servo para 90° reales", 90, 60, 120, unidad="°",
       ayuda="Cuánto hay que mover el número del servo para que el eslabón 1 gire 90° de verdad "
             "(de vertical a horizontal). 90 = el servo es exacto. Medido: vertical 98, horizontal 15 → 83."),
    _p("br_codo_r90", "brazo_servo", "Codo: grados de servo para 90° reales", 90, 60, 120, unidad="°",
       ayuda="Cuánto hay que mover el número del servo para que el eslabón 2 gire 90° respecto del 1. "
             "Medido: alineado 87, a 90° → 171 → 84."),
    _p("br_hom_min", "brazo_servo", "Hombro mínimo", 0, 0, 180, unidad="°"),
    _p("br_hom_max", "brazo_servo", "Hombro máximo", 180, 0, 180, unidad="°"),
    _p("br_codo_min", "brazo_servo", "Codo mínimo", 0, 0, 180, unidad="°"),
    _p("br_codo_max", "brazo_servo", "Codo máximo", 180, 0, 180, unidad="°"),
    _p("br_home_hom", "brazo_servo", "Home · hombro", 90, 0, 180, unidad="°",
       ayuda="Posición a la que van los servos al energizarlos y con 'Home'."),
    _p("br_home_codo", "brazo_servo", "Home · codo", 90, 0, 180, unidad="°"),
    _p("br_grip_abierto", "brazo_servo", "Gripper abierto", 120, 0, 180, unidad="°"),
    _p("br_grip_cerrado", "brazo_servo", "Gripper cerrado", 60, 0, 180, unidad="°",
       ayuda="No lo cierres de más: el servo queda forzando y calienta."),
    _p("br_us_min", "brazo_servo", "Pulso a 0°", 500, 300, 1500, unidad="µs"),
    _p("br_us_max", "brazo_servo", "Pulso a 180°", 2500, 1500, 2700, unidad="µs"),
    _p("br_vel", "brazo_servo", "Suavizado servos (ms por grado)", 10, 0, 50, unidad="ms",
       ayuda="0 = va directo. 10 = 100°/s."),
    # --- tareas: agarrar / dejar en caja ----------------------------------------
    _p("br_aprox_dz", "brazo_tareas", "Altura de aproximación para agarrar", 40, 0, 150, unidad="mm",
       ayuda="Al agarrar en (x,y,z) primero va a (x,y,z + esto) con la pinza abierta y después baja."),
    _p("br_grip_espera", "brazo_tareas", "Espera al abrir/cerrar la pinza", 400, 0, 3000, unidad="ms"),
    _p("br_caja_n", "brazo_tareas", "Posiciones de caja en uso", 1, 1, 3,
       ayuda="Cada caja tiene un punto de aproximación (por donde entra) y el punto donde deja/agarra."),
    _p("br_caja1_ax", "brazo_tareas", "Caja 1 · aproximación X", -143, -300, 400, unidad="mm"),
    _p("br_caja1_ay", "brazo_tareas", "Caja 1 · aproximación Y", -2, -300, 400, unidad="mm"),
    _p("br_caja1_az", "brazo_tareas", "Caja 1 · aproximación Z", 83, -300, 400, unidad="mm"),
    _p("br_caja1_x", "brazo_tareas", "Caja 1 · dejar X", -111, -300, 400, unidad="mm"),
    _p("br_caja1_y", "brazo_tareas", "Caja 1 · dejar Y", -2, -300, 400, unidad="mm"),
    _p("br_caja1_z", "brazo_tareas", "Caja 1 · dejar Z", 70, -300, 400, unidad="mm"),
    _p("br_caja2_ax", "brazo_tareas", "Caja 2 · aproximación X", -143, -300, 400, unidad="mm"),
    _p("br_caja2_ay", "brazo_tareas", "Caja 2 · aproximación Y", -2, -300, 400, unidad="mm"),
    _p("br_caja2_az", "brazo_tareas", "Caja 2 · aproximación Z", 83, -300, 400, unidad="mm"),
    _p("br_caja2_x", "brazo_tareas", "Caja 2 · dejar X", -111, -300, 400, unidad="mm"),
    _p("br_caja2_y", "brazo_tareas", "Caja 2 · dejar Y", -2, -300, 400, unidad="mm"),
    _p("br_caja2_z", "brazo_tareas", "Caja 2 · dejar Z", 70, -300, 400, unidad="mm"),
    _p("br_caja3_ax", "brazo_tareas", "Caja 3 · aproximación X", -143, -300, 400, unidad="mm"),
    _p("br_caja3_ay", "brazo_tareas", "Caja 3 · aproximación Y", -2, -300, 400, unidad="mm"),
    _p("br_caja3_az", "brazo_tareas", "Caja 3 · aproximación Z", 83, -300, 400, unidad="mm"),
    _p("br_caja3_x", "brazo_tareas", "Caja 3 · dejar X", -111, -300, 400, unidad="mm"),
    _p("br_caja3_y", "brazo_tareas", "Caja 3 · dejar Y", -2, -300, 400, unidad="mm"),
    _p("br_caja3_z", "brazo_tareas", "Caja 3 · dejar Z", 70, -300, 400, unidad="mm"),
]

GRUPOS = {
    "mapeo": "Mapeo e inversión de ruedas",
    "traccion": "PWM avance / retroceso",
    "giro": "PWM giro en el lugar",
    "lateral": "PWM movimiento lateral",
    "arranque": "Arranque y seguridad",
    "linea": "Seguimiento de línea",
    "ir": "Sensores IR",
    "objetos": "Obstáculos y marcas",
    "esquive": "Esquive (por la izquierda, 5 fases)",
    "servo": "Servo y ultrasonido",
    "brazo_geo": "Brazo · geometría (mm)",
    "brazo_nema": "Brazo · NEMA y encoder",
    "brazo_servo": "Brazo · servos",
    "brazo_tareas": "Brazo · tareas y posiciones de caja",
}

META = {m["k"]: m for m in PARAMS_CHASIS + PARAMS_BRAZO}
CLAVES_CHASIS = [m["k"] for m in PARAMS_CHASIS]
CLAVES_BRAZO = [m["k"] for m in PARAMS_BRAZO]


def valores_default():
    return {m["k"]: m["def"] for m in PARAMS_CHASIS + PARAMS_BRAZO}


def validar(k, v):
    """Devuelve el valor validado (int dentro de rango) o lanza ValueError."""
    m = META.get(k)
    if m is None:
        raise ValueError(f"parámetro desconocido: {k}")
    v = int(round(float(v)))
    return max(m["min"], min(m["max"], v))


# ============================================================
# ESTADO COMPARTIDO
# ============================================================
class Estado:
    def __init__(self):
        self.lock = threading.Lock()
        self.mqtt_ok = False
        self.tel = {}
        self.tel_ts = 0.0
        self.robot_params = {}
        self.robot_params_ts = 0.0
        self.eventos = deque(maxlen=400)
        self.ev_id = 0
        self.barrido = {}            # angulo -> (cm, ts)
        self.brazo_estado = ""
        self.brazo_ts = 0.0
        self.brazo_tel = {}
        self.brazo_tel_ts = 0.0
        self.brazo_params = {}
        self.brazo_params_ts = 0.0
        self.valores = valores_default()
        self.guardado_ts = None
        self.sin_guardar = False
        self.auto_enviar = True
        self.robot_estaba_online = False

    def evento(self, origen, texto):
        with self.lock:
            self.ev_id += 1
            self.eventos.append({"id": self.ev_id, "t": time.strftime("%H:%M:%S"),
                                 "o": origen, "x": texto})
        print(f"[{origen}] {texto}")


E = Estado()

# ============================================================
# PERSISTENCIA
# ============================================================
def cargar_params():
    if not os.path.exists(ARCHIVO_PARAMS):
        E.evento("panel", "Sin params guardados: se usan los valores por defecto")
        return
    try:
        with open(ARCHIVO_PARAMS, "r", encoding="utf-8") as f:
            data = json.load(f)
        vals = data.get("valores", {})
        n = 0
        for k, v in vals.items():
            if k in META:
                E.valores[k] = validar(k, v)
                n += 1
        E.guardado_ts = data.get("guardado")
        E.auto_enviar = bool(data.get("auto_enviar", True))
        E.evento("panel", f"Parámetros cargados ({n}) de {os.path.basename(ARCHIVO_PARAMS)}")
    except Exception as ex:
        E.evento("panel", f"ERROR leyendo {ARCHIVO_PARAMS}: {ex}")


def guardar_params():
    os.makedirs(DIR_HISTORIAL, exist_ok=True)
    if os.path.exists(ARCHIVO_PARAMS):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        shutil.copy2(ARCHIVO_PARAMS, os.path.join(DIR_HISTORIAL, f"params_{stamp}.json"))
    ahora = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with E.lock:
        data = {"guardado": ahora, "auto_enviar": E.auto_enviar, "valores": dict(E.valores)}
    tmp = ARCHIVO_PARAMS + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, ARCHIVO_PARAMS)
    with E.lock:
        E.guardado_ts = ahora
        E.sin_guardar = False
    E.evento("panel", f"Parámetros guardados ({ahora})")


def generar_h(claves, nombre, macro):
    ahora = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lineas = [
        f"// {nombre} - generado por panel_rastrojero.py el {ahora}",
        "// Reemplazar este archivo en la carpeta del sketch y volver a flashear.",
        "// Formato: X(nombre, valor)   -  NO cambiar nombres ni orden a mano.",
        "#pragma once",
        "",
        f"#define {macro}(X) \\",
    ]
    actual_grupo = None
    for k in claves:
        m = META[k]
        if m["grupo"] != actual_grupo:
            actual_grupo = m["grupo"]
            lineas.append(f"  /* ---- {GRUPOS[actual_grupo]} ---- */ \\")
        com = m["label"] + (f" [{m['unidad']}]" if m["unidad"] else "")
        com = com.replace("*/", "")
        lineas.append(f"  X({k}, {E.valores[k]}) /* {com} */ \\")
    lineas.append("  /* fin */")
    lineas.append("")
    return "\n".join(lineas)


# ============================================================
# MQTT
# ============================================================
def _crear_cliente():
    cid = f"panel-rastrojero-{random.randint(0, 0xffff):04x}"
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
    except AttributeError:          # paho-mqtt 1.x
        return mqtt.Client(client_id=cid)


cliente = _crear_cliente()


def on_connect(client, userdata, flags, rc, properties=None):
    ok = (rc == 0) or (getattr(rc, "value", None) == 0)
    if ok:
        E.mqtt_ok = True
        for t in (T_CONFIG_ACTUAL, T_TELEMETRIA, T_EVENTO, T_SENSADO, T_QR_PEDIR,
                  T_BRAZO_ESTADO, T_ESTADO_LEGACY, T_BRAZO_TEL, T_BRAZO_CONFIG_ACTUAL):
            client.subscribe(t)
        E.evento("panel", f"Conectado al broker {MQTT_HOST}")
        publicar(T_CONFIG, {"get": 1})
        publicar(T_BRAZO_CONFIG, {"get": 1})
    else:
        E.mqtt_ok = False
        E.evento("panel", f"Error conectando al broker: {rc}")


def on_disconnect(client, userdata, *args):
    E.mqtt_ok = False
    E.evento("panel", "Desconectado del broker (reintentando...)")


def on_message(client, userdata, msg):
    texto = msg.payload.decode("utf-8", errors="replace")
    t = msg.topic
    try:
        if t == T_TELEMETRIA:
            data = json.loads(texto)
            ahora = time.time()
            with E.lock:
                volvio = (ahora - E.tel_ts) > TIMEOUT_ROBOT_S
                E.tel = data
                E.tel_ts = ahora
            if volvio:
                E.evento("panel", "Robot ONLINE (telemetría recibida)")
                if E.auto_enviar:
                    threading.Thread(target=enviar_todo, args=("auto al reconectar",), daemon=True).start()
                else:
                    publicar(T_CONFIG, {"get": 1})
        elif t == T_CONFIG_ACTUAL:
            data = json.loads(texto)
            with E.lock:
                E.robot_params = data.get("p", {})
                E.robot_params_ts = time.time()
        elif t == T_SENSADO:
            data = json.loads(texto)
            with E.lock:
                E.barrido[int(data["a"])] = (int(data["d"]), time.time())
        elif t == T_EVENTO:
            E.evento("robot", texto)
        elif t == T_ESTADO_LEGACY:
            E.evento("robot", f"(estado) {texto}")
        elif t == T_QR_PEDIR:
            vr = globals().get("vision_rastrojero")
            if vr is not None and vr.pedido_qr(E.valores.get("qr_timeout", 8000)):
                E.evento("robot", "Pide escaneo de QR: lo busca la cámara del celular")
            else:
                E.evento("robot", "Pide escaneo de QR (usar 'Simular QR' o activar la respuesta automática en Visión)")
        elif t == T_BRAZO_ESTADO:
            with E.lock:
                E.brazo_estado = texto
                E.brazo_ts = time.time()
            E.evento("brazo", texto)
        elif t == T_BRAZO_TEL:
            data = json.loads(texto)
            ahora = time.time()
            with E.lock:
                volvio = (ahora - E.brazo_tel_ts) > TIMEOUT_ROBOT_S
                E.brazo_tel = data
                E.brazo_tel_ts = ahora
            if volvio:
                E.evento("panel", "Brazo ONLINE (telemetría recibida)")
                if E.auto_enviar:
                    threading.Thread(target=enviar_todo, args=("auto al reconectar el brazo", "brazo"),
                                     daemon=True).start()
                else:
                    publicar(T_BRAZO_CONFIG, {"get": 1})
        elif t == T_BRAZO_CONFIG_ACTUAL:
            data = json.loads(texto)
            with E.lock:
                E.brazo_params = data.get("p", {})
                E.brazo_params_ts = time.time()
    except Exception as ex:
        E.evento("panel", f"Mensaje inválido en {t}: {ex}")


def publicar(topico, payload, qos=0):
    data = payload if isinstance(payload, str) else json.dumps(payload, separators=(",", ":"))
    if not cliente.is_connected():
        E.evento("panel", f"NO ENVIADO (broker desconectado): {topico} {data}")
        return False
    cliente.publish(topico, data.encode("utf-8"), qos=qos)
    return True


def enviar_params(claves):
    """Envía cada parámetro a su ESP32 (chasis o brazo) en bloques chicos (buffer del ESP32)."""
    ok = True
    for lista, topico in ((CLAVES_CHASIS, T_CONFIG), (CLAVES_BRAZO, T_BRAZO_CONFIG)):
        ks = [k for k in claves if k in lista]
        for i in range(0, len(ks), 12):
            bloque = {k: E.valores[k] for k in ks[i:i + 12]}
            ok = publicar(topico, {"set": bloque}, qos=1) and ok
            time.sleep(0.08)
    return ok


def enviar_todo(motivo="manual", cual="todo"):
    claves = {"chasis": CLAVES_CHASIS, "brazo": CLAVES_BRAZO}.get(cual, CLAVES_CHASIS + CLAVES_BRAZO)
    ok = enviar_params(claves)
    if ok:
        destino = {"chasis": "al chasis", "brazo": "al brazo"}.get(cual, "al chasis y al brazo")
        E.evento("panel", f"Enviados {len(claves)} parámetros {destino} ({motivo})")
    return ok


cliente.on_connect = on_connect
cliente.on_disconnect = on_disconnect
cliente.on_message = on_message
cliente.tls_set(tls_version=ssl.PROTOCOL_TLSv1_2)
cliente.username_pw_set(MQTT_USER, MQTT_PASS)
cliente.reconnect_delay_set(min_delay=1, max_delay=10)

# ============================================================
# CINEMÁTICA INVERSA DEL BRAZO (MISMA cuenta que ikCalcular() de Control_Brazo_ESP32.ino)
#   q1 = eslabón 1 sobre la horizontal, q2 = eslabón 2 respecto del 1 (+ = hacia arriba)
#   servo_hombro = br_hom_cero  ± q1·(br_hom_r90/90)     servo_codo = br_codo_cero ± q2·(br_codo_r90/90)
# ============================================================
def _envolver180(d):
    while d > 180.0:
        d -= 360.0
    while d <= -180.0:
        d += 360.0
    return d


BASE_MAX_DURO = 73.0   # tope antihorario por los cables del NEMA (igual que BASE_MAX_DURO del firmware)


def _base_max_ef(v):
    return min(float(v["br_base_max"]), BASE_MAX_DURO)


def _base_en_rango(d, v):
    """Misma cuenta que baseEnRango() del firmware: lleva el ángulo al equivalente dentro de
    [br_base_min, tope] sin dar la vuelta por el lado antihorario (-180 queda en -180, no +180)."""
    d = _envolver180(d)
    mn, mx = float(v["br_base_min"]), _base_max_ef(v)
    if d > mx and d - 360.0 >= mn - 0.05:
        d -= 360.0
    elif d < mn and d + 360.0 <= mx + 0.05:
        d += 360.0
    return d


def ik_brazo(x, y, z):
    """Devuelve (angulos, error, nota). Si el error es de límites, igual devuelve los ángulos.
    Misma cuenta que ikCalcular() del firmware:
    - prueba llegar DE FRENTE (base mirando al punto) y POR ATRÁS (base girada 180° y el brazo
      estirado hacia atrás), en el orden que dice br_alcance
    - para cada una prueba las dos soluciones de codo (primero br_codo_arriba)
    - compensa el corrimiento lateral de la pinza (br_dy_pinza) girando la base
    - ángulos de servo con un decimal"""
    v = E.valores
    L1, L2 = v["br_eslabon1"], v["br_eslabon2"]
    H = v["br_h_suelo"] + v["br_h_nema"] + v["br_dz_hombro"]
    dy = v.get("br_dy_pinza", 0)
    modo = v.get("br_alcance", 0)
    orden = {0: (1, -1), 3: (-1, 1), 1: (1,), 2: (-1,)}.get(modo, (1, -1))
    rt = math.hypot(x, y)
    if rt <= abs(dy) and not (rt < 1 and abs(dy) < 0.5):
        return None, f"Demasiado cerca del eje del NEMA (la pinza está corrida {dy} mm de costado)", None
    rp = math.sqrt(max(0.0, rt * rt - dy * dy))
    phi = math.atan2(y, x) if rt >= 1 else 0.0
    sh = -1 if v["br_hom_inv"] else 1
    sc = -1 if v["br_codo_inv"] else 1
    kh = v.get("br_hom_r90", 90) / 90.0          # escala real de cada servo (grados de servo por grado real)
    kc = v.get("br_codo_r90", 90) / 90.0
    primero = None
    for sgn in orden:                                   # +1 = de frente, -1 = por atrás
        if rt < 1 and abs(dy) < 0.5:
            base = 0.0
        else:
            base = round(_base_en_rango(math.degrees(phi - math.atan2(dy, sgn * rp)), v), 1)
        r = sgn * rp - v["br_dx_hombro"]
        zr = z - H
        d = math.hypot(r, zr)
        if d > L1 + L2 or d < abs(L1 - L2):
            if primero is None:
                primero = (None, (f"Fuera de alcance: el punto está a {d:.0f} mm del eje del hombro "
                                  f"(alcance {abs(L1 - L2)}..{L1 + L2} mm; hombro a {H} mm del cero de Z)"), None)
            continue
        c2 = max(-1.0, min(1.0, (r * r + zr * zr - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
        q2abs = math.acos(c2)
        for k in (0, 1):
            arriba = bool(v["br_codo_arriba"]) != (k == 1)
            # codo arriba = codo por encima de la recta hombro-punto: de frente es q2<0, por atrás q2>0
            q2 = (-sgn * q2abs) if arriba else (sgn * q2abs)
            q1 = math.atan2(zr, r) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
            angs = {"base": base,
                    "hombro": round(v["br_hom_cero"] + sh * kh * _envolver180(math.degrees(q1)), 1),
                    "codo": round(v["br_codo_cero"] + sc * kc * math.degrees(q2), 1)}
            fuera = []
            for j, kmin, kmax in (("base", "br_base_min", "br_base_max"), ("hombro", "br_hom_min", "br_hom_max"),
                                  ("codo", "br_codo_min", "br_codo_max")):
                hi = _base_max_ef(v) if j == "base" else v[kmax]
                if not (v[kmin] - 0.05 <= angs[j] <= hi + 0.05):
                    fuera.append(f"{j} {angs[j]}° fuera de [{v[kmin]}, {hi:g}]")
            if not fuera:
                notas = []
                if sgn < 0 and not (rt < 1 and abs(dy) < 0.5):
                    notas.append("por atrás (base girada 180°)")
                if k == 1:
                    notas.append("con la otra solución de codo")
                return angs, None, (", ".join(notas) if notas else None)
            if primero is None or primero[0] is None:
                primero = (angs, "Fuera de límites: " + "; ".join(fuera), None)
    return primero


def limitar_brazo(a):
    v = E.valores
    avisos = []
    g_lo, g_hi = sorted((v["br_grip_abierto"], v["br_grip_cerrado"]))
    lims = {"base": (v["br_base_min"], _base_max_ef(v)), "hombro": (v["br_hom_min"], v["br_hom_max"]),
            "codo": (v["br_codo_min"], v["br_codo_max"]), "gripper": (g_lo, g_hi)}
    out = {}
    for j, (lo, hi) in lims.items():
        if j not in a:
            continue
        pedido = int(round(float(a[j]))) if j == "gripper" else round(float(a[j]), 1)
        val = max(lo, min(hi, pedido))
        if val != pedido:
            avisos.append(f"{j} limitado a {val}° (pedido {pedido}°)")
        out[j] = val
    return out, avisos


# ============================================================
# FLASK
# ============================================================
app = Flask(__name__)


@app.route("/")
def index():
    return render_template("panel.html")


@app.route("/api/estado")
def api_estado():
    desde = int(request.args.get("desde", 0))
    ahora = time.time()
    with E.lock:
        evs = [e for e in E.eventos if e["id"] > desde]
        online = (ahora - E.tel_ts) < TIMEOUT_ROBOT_S
        barrido = {a: d for a, (d, ts) in E.barrido.items() if ahora - ts < 30}
        out = {
            "mqtt": E.mqtt_ok and cliente.is_connected(),
            "online": online,
            "tel": E.tel if online else {},
            "tel_edad": round(ahora - E.tel_ts, 1) if E.tel_ts else None,
            "eventos": evs,
            "robot_params": E.robot_params,
            "robot_params_edad": round(ahora - E.robot_params_ts, 1) if E.robot_params_ts else None,
            "barrido": barrido,
            "brazo_estado": E.brazo_estado,
            "brazo_edad": round(ahora - E.brazo_ts, 1) if E.brazo_ts else None,
            "brazo_online": (ahora - E.brazo_tel_ts) < TIMEOUT_ROBOT_S,
            "brazo_tel": E.brazo_tel if (ahora - E.brazo_tel_ts) < TIMEOUT_ROBOT_S else {},
            "brazo_tel_edad": round(ahora - E.brazo_tel_ts, 1) if E.brazo_tel_ts else None,
            "brazo_params": E.brazo_params,
            "brazo_params_edad": round(ahora - E.brazo_params_ts, 1) if E.brazo_params_ts else None,
            "sin_guardar": E.sin_guardar,
            "guardado": E.guardado_ts,
            "auto_enviar": E.auto_enviar,
        }
    return jsonify(out)


@app.route("/api/cmd", methods=["POST"])
def api_cmd():
    cmd = request.get_json(force=True) or {}
    c = cmd.get("c", "")
    if not c:
        return jsonify({"ok": False, "error": "falta 'c'"}), 400
    if c == "stop":
        mr = globals().get("mision_rastrojero")
        if mr is not None and not cmd.get("suave"):
            mr.abortar()
        ok = publicar(T_CMD, {"c": "stop"}, qos=1)
        if cmd.get("suave"):        # soltar un botón en modo "mantener"
            return jsonify({"ok": ok})
        publicar(T_BRAZO_CMD, {"c": "stop"}, qos=1)
        E.evento("panel", "STOP enviado")
        return jsonify({"ok": ok})
    if c == "sensado":
        with E.lock:
            E.barrido.clear()
    ok = publicar(T_CMD, cmd)
    # no loguear cada refresco del modo "mantener"
    if not (c == "mover" and int(cmd.get("ms", 0)) == 0 and cmd.get("refresco")):
        E.evento("panel", f"→ {json.dumps(cmd, ensure_ascii=False)}")
    return jsonify({"ok": ok})


@app.route("/api/params", methods=["GET"])
def api_params_get():
    with E.lock:
        vals = dict(E.valores)
    return jsonify({"chasis": PARAMS_CHASIS, "brazo": PARAMS_BRAZO, "grupos": GRUPOS,
                    "valores": vals, "defaults": valores_default()})


@app.route("/api/params", methods=["POST"])
def api_params_set():
    body = request.get_json(force=True) or {}
    nuevos = body.get("valores", {})
    cambiados = {}
    errores = []
    for k, v in nuevos.items():
        try:
            val = validar(k, v)
        except (ValueError, TypeError) as ex:
            errores.append(str(ex))
            continue
        with E.lock:
            if E.valores.get(k) != val:
                E.valores[k] = val
                cambiados[k] = val
                E.sin_guardar = True
    enviado = False
    if body.get("enviar", True) and cambiados:
        enviado = enviar_params(list(cambiados.keys()))
    if cambiados:
        E.evento("panel", "Param: " + ", ".join(f"{k}={v}" for k, v in cambiados.items()))
    return jsonify({"ok": not errores, "cambiados": cambiados, "errores": errores, "enviado": enviado,
                    "valores": {k: E.valores[k] for k in nuevos if k in META}})


@app.route("/api/params/accion", methods=["POST"])
def api_params_accion():
    body = request.get_json(force=True) or {}
    acc = body.get("accion")
    if acc == "guardar":
        guardar_params()
    elif acc == "enviar_todo":
        enviar_todo()
    elif acc == "leer_robot":
        publicar(T_CONFIG, {"get": 1})
        publicar(T_BRAZO_CONFIG, {"get": 1})
    elif acc == "adoptar_robot":
        with E.lock:
            rp = {k: v for k, v in E.robot_params.items() if k in CLAVES_CHASIS}
            rp.update({k: v for k, v in E.brazo_params.items() if k in CLAVES_BRAZO})
        n = 0
        for k, v in rp.items():
            if k in META:
                with E.lock:
                    E.valores[k] = validar(k, v)
                n += 1
        with E.lock:
            E.sin_guardar = True
        E.evento("panel", f"Adoptados {n} valores del robot (falta Guardar)")
    elif acc == "restaurar":
        grupo = body.get("grupo")
        with E.lock:
            for m in PARAMS_CHASIS + PARAMS_BRAZO:
                if grupo in (None, "", m["grupo"]):
                    E.valores[m["k"]] = m["def"]
            E.sin_guardar = True
        E.evento("panel", f"Restaurados valores por defecto ({grupo or 'todos'}) - falta Guardar/Enviar")
    elif acc == "auto_enviar":
        with E.lock:
            E.auto_enviar = bool(body.get("valor"))
            E.sin_guardar = True
    else:
        return jsonify({"ok": False, "error": "acción desconocida"}), 400
    with E.lock:
        vals = dict(E.valores)
    return jsonify({"ok": True, "valores": vals})


@app.route("/api/export/<cual>")
def api_export(cual):
    if cual == "chasis":
        txt = generar_h(CLAVES_CHASIS, "config_rastrojero.h", "PARAMS")
        nombre = "config_rastrojero.h"
    elif cual == "brazo":
        txt = generar_h(CLAVES_BRAZO, "config_brazo.h", "PARAMS_BRAZO")
        nombre = "config_brazo.h"
    else:
        return "no existe", 404
    return Response(txt, mimetype="text/plain",
                    headers={"Content-Disposition": f'attachment; filename="{nombre}"'})


def _cmd_brazo(cmd, qos=0):
    grip = cmd.get("grip") if cmd.get("c") == "agarrar" else None
    if grip is not None:
        # 29/11: cierre de la pinza según la caja. El firmware actual cierra hasta br_grip_cerrado, así que se le
        # manda ese valor temporal (sin guardarlo) y se restaura cuando termina la tarea. El firmware nuevo
        # además lee "grip" del comando directamente.
        grip = max(float(E.valores["br_grip_abierto"]), min(180.0, float(grip)))
        cmd["grip"] = round(grip, 1)
        desde = E.ev_id
        publicar(T_BRAZO_CONFIG, {"set": {"br_grip_cerrado": cmd["grip"]}}, qos=1)
        time.sleep(0.15)
        threading.Thread(target=_restaurar_grip, args=(desde,), daemon=True).start()
    ok = publicar(T_BRAZO_CMD, cmd, qos=qos)
    E.evento("panel", f"→ brazo {json.dumps(cmd, ensure_ascii=False)}")
    return ok


def _restaurar_grip(desde, timeout_s=120):
    fin = ("terminada", "abortada", "cancelada", "no entra", "servos apagados", "NEMA deshabilitado")
    hasta = time.time() + timeout_s
    while time.time() < hasta:
        with E.lock:
            hecho = any(e["id"] > desde and e["o"] == "brazo" and e["x"].startswith("tarea 'agarrar'")
                        and any(f in e["x"] for f in fin) for e in E.eventos)
        if hecho:
            break
        time.sleep(0.3)
    publicar(T_BRAZO_CONFIG, {"set": {"br_grip_cerrado": E.valores["br_grip_cerrado"]}}, qos=1)


@app.route("/api/brazo", methods=["POST"])
def api_brazo():
    body = request.get_json(force=True) or {}
    modo = body.get("modo")
    enviar = bool(body.get("enviar", False))
    v = E.valores
    try:
        if modo == "cartesiano":
            x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
            angs, err, nota = ik_brazo(x, y, z)
            if err:
                return jsonify({"ok": False, "error": err, "angulos": angs})
            ok = True
            if enviar:   # la IK la vuelve a calcular el ESP32 con sus parámetros
                cmd = {"c": "xyz", "x": round(x, 1), "y": round(y, 1), "z": round(z, 1)}
                if "gripper" in body:
                    cmd["gripper"] = int(body["gripper"])
                if body.get("directo"):
                    cmd["directo"] = 1      # sin pasar por home (el ESP32 igual va directo si la base no gira)
                ok = _cmd_brazo(cmd)
            return jsonify({"ok": ok, "angulos": angs, "avisos": [nota] if nota else []})

        if modo == "articular":
            angs, avisos = limitar_brazo({j: body[j] for j in ("base", "hombro", "codo", "gripper") if j in body})
            ok = _cmd_brazo({"c": "articular", **angs}) if enviar else True
            return jsonify({"ok": ok, "angulos": angs, "avisos": avisos})

        if modo == "enc_cero":
            with E.lock:
                tel = dict(E.brazo_tel)
                online = (time.time() - E.brazo_tel_ts) < TIMEOUT_ROBOT_S
            if not online:
                return jsonify({"ok": False, "error": "El brazo no está online"})
            if tel.get("mag") != "ok" or tel.get("raw") is None:
                return jsonify({"ok": False, "error": f"Encoder sin lectura válida (estado: {tel.get('mag')})"})
            if tel.get("mov"):
                return jsonify({"ok": False, "error": "Esperá a que la base termine de moverse"})
            val = validar("br_enc_cero", tel["raw"])
            with E.lock:
                E.valores["br_enc_cero"] = val
                E.sin_guardar = True
            enviar_params(["br_enc_cero"])
            E.evento("panel", f"Cero del encoder fijado en raw={val} (falta Guardar)")
            return jsonify({"ok": True, "valor": val})

        if modo == "abrir":
            cmd = {"c": "gripper", "ang": v["br_grip_abierto"]}
        elif modo == "cerrar":
            cmd = {"c": "gripper", "ang": v["br_grip_cerrado"]}
        elif modo in ("motor", "servos"):
            cmd = {"c": modo, "en": 1 if body.get("en") else 0}
        elif modo == "jog":
            cmd = {"c": "jog", "grados": float(body["grados"]), "libre": 1 if body.get("libre") else 0}
        elif modo == "pasos":
            cmd = {"c": "pasos", "n": int(body["n"])}
        elif modo == "base":
            if float(body["ang"]) > BASE_MAX_DURO + 0.05:   # tope duro: tampoco con 'libre'
                return jsonify({"ok": False, "error": f"La base no puede pasar de {BASE_MAX_DURO:g}° antihorario (cables del NEMA)"}), 400
            cmd = {"c": "base", "ang": float(body["ang"]), "libre": 1 if body.get("libre") else 0}
        elif modo == "prueba":
            cmd = {"c": "prueba", "grados": float(body.get("grados", 90))}
        elif modo in ("home", "sync", "stop"):
            cmd = {"c": modo}
        elif modo == "agarrar":
            x, y, z = float(body["x"]), float(body["y"]), float(body["z"])
            dz = v["br_aprox_dz"]
            for pz, nombre in ((z + dz, "aproximación"), (z, "agarre")):
                _, err, _ = ik_brazo(x, y, pz)
                if err:
                    return jsonify({"ok": False, "error": f"Punto de {nombre} ({x:.0f}, {y:.0f}, {pz:.0f}): {err}"})
            cmd = {"c": "agarrar", "x": round(x, 1), "y": round(y, 1), "z": round(z, 1)}
            if body.get("grip") is not None:
                cmd["grip"] = float(body["grip"])
        elif modo in ("dejar", "tomar_caja"):
            n = int(body.get("n", 1))
            if not 1 <= n <= v["br_caja_n"]:
                return jsonify({"ok": False, "error": f"Caja {n} no configurada (posiciones en uso: {v['br_caja_n']})"})
            for suf, nombre in (("a", "aproximación"), ("", "dejar")):
                px, py, pz = (v[f"br_caja{n}_{suf}{e}"] for e in "xyz")
                _, err, _ = ik_brazo(px, py, pz)
                if err:
                    return jsonify({"ok": False, "error": f"Caja {n}, punto de {nombre} ({px}, {py}, {pz}): {err}"})
            cmd = {"c": modo, "n": n}
        else:
            return jsonify({"ok": False, "error": "modo inválido"}), 400
    except (KeyError, ValueError, TypeError):
        return jsonify({"ok": False, "error": "valores inválidos"}), 400
    ok = _cmd_brazo(cmd, qos=1 if modo in ("stop", "motor", "servos") else 0)
    return jsonify({"ok": ok, "cmd": cmd})


@app.route("/api/qr_simular", methods=["POST"])
def api_qr_simular():
    res = (request.get_json(force=True) or {}).get("resultado", "posicion_correcta")
    ok = publicar(T_QR_RESP, {"resultado": res})
    E.evento("panel", f"QR simulado: {res}")
    return jsonify({"ok": ok})


# ============================================================
# VISIÓN (cámara del celular): rutas en vision_rastrojero.py
# ============================================================
def _publicar_qr(resultado, texto):
    return publicar(T_QR_RESP, {"resultado": resultado, "qr": str(texto)[:40]}, qos=1)


try:
    import vision_rastrojero
    vision_rastrojero.registrar(app, E.evento, ik_brazo, _publicar_qr, lambda: E.valores)
except Exception as ex:          # el panel sigue funcionando sin la pestaña Visión
    print(f"[visión] no disponible: {ex}")

try:
    import mision_rastrojero
    mision_rastrojero.registrar(app, E, publicar, _cmd_brazo, ik_brazo, vision_rastrojero, T_CMD, T_CONFIG)
except Exception as ex:
    print(f"[misión] no disponible: {ex}")


# ============================================================
if __name__ == "__main__":
    cargar_params()
    try:
        cliente.connect_async(MQTT_HOST, MQTT_PORT, keepalive=30)
        cliente.loop_start()
    except Exception as ex:
        E.evento("panel", f"No se pudo iniciar MQTT: {ex}")

    import socket
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
    except Exception:
        ip = "localhost"
    print("=" * 60)
    print(f" PANEL RASTROJERO  ->  http://localhost:{PUERTO_WEB}   |   http://{ip}:{PUERTO_WEB}")
    print(f" Cámara del celular ->  abrir en Chrome del teléfono:  http://{ip}:{PUERTO_WEB}/cam")
    print("=" * 60)
    app.run(host="0.0.0.0", port=PUERTO_WEB, debug=False, threaded=True, use_reloader=False)
