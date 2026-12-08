![Logo Institucional](https://github.com/JonatanBogadoUNLZ/PPS-Jonatan-Bogado/blob/9952aac097aca83a1aadfc26679fc7ec57369d82/LOGO%20AZUL%20HORIZONTAL%20-%20fondo%20transparente.png)

# Rastrobot – Robotito: robot logístico autónomo con brazo manipulador

📄 **Brief del proyecto:** [Brief del proyecto - Rastrobot - Lucas Toranzo.pdf](INFORMES/Brief%20del%20proyecto%20-%20Rastrobot%20-%20Lucas%20Toranzo.pdf) — qué es el robot, para qué sirve y cómo funciona, explicado sin contenido técnico.

**Link al video del robot en acción:** [https://youtu.be/E67zNxqPKug?feature=shared](https://youtu.be/4h2SyhocxGw)


**Tipo:** PF
**Año:** 2025 — **Cuatrimestre:** 1C

**Carrera:** Ingeniería Mecatrónica

**Materia / Curso:** Proyecto en Ingeniería Mecatrónica

**Docente / Cátedra:** Ing. Ezequiel Blanca · Ing. Cristian Lukaszewicz · Ing. Juan Szombach

**Autor/es:** TORANZO, Lucas Martín

---

## Introducción / Objetivo

**Contexto:**
en depósitos, e-commerce, talleres y hospitales gran parte del tiempo operativo se va en trasladar cajas livianas entre estanterías y puntos de despacho (*picking*). Es una tarea repetitiva, de bajo valor agregado y propensa a errores de identificación.

**Problema a resolver:**
automatizar el recorrido, la identificación de la posición y la toma de cajas pequeñas sin infraestructura costosa, con un vehículo económico que se pueda reconfigurar.

**Objetivo general:**
desarrollar un vehículo autónomo que siga un circuito marcado en el piso, se detenga en las estaciones, confirme la posición leyendo un código QR, localice la caja con visión artificial y la tome con un brazo robótico para depositarla en su caja trasera.

**Objetivos específicos:**
- Navegación por seguimiento de línea con esquive de obstáculos.
- Identificación de estaciones mediante marcas en el piso y códigos QR.
- Localización de la caja por visión (cámara de celular + OpenCV) y cinemática inversa del brazo.
- Panel web para operar, calibrar y despachar misiones por MQTT.

---

## Índice
- [Brief](#brief)
- [Descripción técnica](#descripción-técnica)
- [Arquitectura del sistema](#arquitectura-del-sistema)
- [Instrucciones de uso](#instrucciones-de-uso)
- [Tecnologías utilizadas](#tecnologías-utilizadas)
- [Listado de componentes](#listado-de-componentes)
- [Esquemáticos / Planos](#esquemáticos--planos)
- [Fotos / Videos](#fotos--videos)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Autor](#autor)
- [Licencia](#licencia)

---

## Brief

**One-liner:**
robot logístico autónomo que recorre un circuito, identifica estaciones por QR y toma cajas con un brazo guiado por visión, para automatizar el *picking* liviano a bajo costo.

**Elevator pitch:**
este proyecto **Rastrobot – Robotito** (tipo **PF**, **2025 1C**) resuelve **el traslado y la recolección manual de cajas livianas** mediante **un carro omnidireccional que sigue líneas, lee códigos QR y toma cajas con un brazo robótico de 3 GDL**.
Está orientado a **depósitos, e-commerce, talleres y hospitales** y permite **ejecutar misiones de recolección sin intervención humana desde un panel web**.
Se implementa con **dos ESP32, MQTT sobre TLS, Python/Flask y OpenCV** y se valida mediante **misiones completas sobre un circuito con estaciones y tarimas**.

### Problema
- **Contexto:** depósitos, e-commerce, talleres y hospitales.
- **Dolor principal:** traslado y recolección manual de cajas: repetitivo, lento y con errores de identificación.
- **Impacto:** tiempo de operarios, errores de *picking* y costo de soluciones industriales.

### Solución propuesta
- **Qué hace (features):**
  - Sigue un circuito marcado en el piso y se detiene en las estaciones (marca perpendicular).
  - Confirma la estación leyendo un código QR con la cámara.
  - Detecta obstáculos con un ultrasonido sobre servo y los esquiva por la izquierda.
  - Localiza la caja sobre la tarima con visión y la toma con el brazo.
  - Deposita la caja en la caja trasera del carro y continúa la misión.
- **Cómo lo hace (alto nivel):** sensores IR / ultrasonido / cámara → ESP32 + servidor Python → motores, NEMA 17 y servos → panel web.
- **Valor diferencial:** bajo costo (menos de USD 1000), piezas impresas en 3D, todos los parámetros calibrables desde el panel sin reflashear y carrocería inspirada en el Rastrojero de IME.

### Alcance
**Incluye:**
- Navegación autónoma por línea con esquive de obstáculos.
- Lectura de QR y localización de cajas por visión.
- Brazo de 3 GDL + gripper con cinemática inversa y homing por encoder.
- Panel web de control, calibración y misiones.

**No incluye (por ahora):**
- Mapeo del entorno ni navegación libre (sin línea).
- Base de carga automática.

### Estado del proyecto
- **Madurez:** prototipo funcional.
- **Qué funciona hoy:** seguimiento de línea, detención en marcas, lectura de QR, esquive de obstáculos, brazo calibrado con cinemática inversa, detección y toma de la caja por visión, panel web.
- **Próximos pasos:** circuito de 3 estaciones con varias cajas, cierre en zona de carga y vuelta al inicio.

### Demo rápida
- **Video:** [https://youtu.be/E67zNxqPKug?feature=shared](https://www.youtube.com/watch?v=4h2SyhocxGw&t=82s)

- **Instrucciones express:**
  1) Encender el robot y esperar que los dos ESP32 se conecten al broker.
  2) Abrir el panel en `http://<IP-de-la-PC>:5000` y la cámara del celular en `/cam`.
  3) En la pestaña de misión, elegir la estación y lanzar la orden.

---

## Descripción técnica

**Chasis y tracción.** Carrocería modular impresa en 3D en tres pisos (potencia, lógica y cabina/caja), sobre un soporte en H con 4 motorreductores de 12 V / 100 rpm y ruedas mecanum en configuración cuadrada de 18 × 18 cm. Dos L298N con PWM directo en los pines IN (ENA/ENB con jumper) y pull-down de 10 kΩ en cada entrada para evitar arranques en el boot.

**Navegación.** Seguimiento de línea continuo con 3 sensores IR (izquierda, centro, derecha): avanza con el centro sobre la línea y corrige girando hacia el lateral que la detecta. Si pierde la línea, barre en el lugar con giros crecientes alternando lados. Los 3 sensores en negro indican una estación: frena y pide el QR. El HC-SR04 va montado sobre un SG90 en el frente; ante un obstáculo, el carro lo esquiva por la izquierda en 5 fases y retoma la línea.

**Brazo.** Base con NEMA 17 en *direct drive* (A4988 a 1/8 de paso) y encoder magnético AS5600 para el homing y la corrección en lazo cerrado. Hombro y codo con servos MG946R y gripper con un S3003. La cinemática inversa considera los offsets reales del montaje y la escala de cada servo, prueba las soluciones de codo arriba/abajo y de frente/por atrás, y valida todos los puntos de una tarea antes de mover. Los servos se mueven en forma coordinada para que todas las articulaciones lleguen juntas.

**Visión.** Un celular montado en el costado del carro transmite la cámara al servidor desde el navegador. El servidor lee el QR de la estación y detecta la caja por color; con una calibración de puntos sobre la tarima convierte píxeles en coordenadas del brazo y estima la pose de la caja para definir el punto y la apertura de agarre.

**Comunicación.** Los dos ESP32 no tienen cable de datos entre sí: hablan con el servidor por MQTT sobre TLS (HiveMQ Cloud). Cada ESP32 prueba varias redes WiFi en orden de prioridad. Todos los parámetros (PWM, tiempos, geometría del brazo, límites) se ajustan en vivo desde el panel y se exportan a los `config_*.h` del firmware.

**Alimentación.** Pack Li-ion 5S (21 V) con BMS, fusible de 10 A y tecla general. Un XL4015 baja a 12 V para los motores y el NEMA; de ese riel salen un XL4016 a 6 V para los servos del brazo y un XL4015 a 5 V para la lógica, y un AMS1117 da 3,3 V para el A4988, los IR y el AS5600.

---

## Arquitectura del sistema

**Entradas (sensores / señales):**
- 3 sensores IR TCRT5000 (seguimiento de línea y marcas).
- Ultrasonido HC-SR04 sobre servo SG90 (obstáculos).
- Encoder magnético AS5600 (posición de la base del brazo).
- Cámara del celular (QR y localización de la caja).

**Procesamiento / Control:**
- ESP32 del chasis: tracción, línea, obstáculos, máquina de estados de la misión.
- ESP32 del brazo: NEMA + encoder, servos, cinemática inversa, LCD.
- Servidor Python (Flask): panel, visión con OpenCV y secuencia de misión.

**Salidas (actuadores / señales):**
- 4 motorreductores 12 V con ruedas mecanum (vía 2 × L298N).
- NEMA 17 (vía A4988) y 3 servos del brazo.
- LCD 16 × 2 I2C con el estado de ambos ESP32.

**Interfaz:**
- Panel web: control manual, calibración de ruedas, línea, servo y brazo, visión y misiones.

```
 Panel web (Flask, PC)  ◄──── MQTT / TLS (HiveMQ Cloud) ────►  ESP32 chasis
        ▲                                                    ESP32 brazo
        │ video (navegador)
   Celular (cámara: QR + ubicación de la caja)
```

---

## Instrucciones de uso

### Requisitos previos
- Arduino IDE con el core ESP32 y las bibliotecas `PubSubClient`, `ArduinoJson` y `AccelStepper`.
- Python 3.10+ con `flask`, `paho-mqtt`, `opencv-python` y `numpy` (`CODIGO/servidor/requirements.txt`).
- Una cuenta de HiveMQ Cloud (o cualquier broker MQTT con TLS).
- Celular con Chrome en la misma red que la PC.

### Instalación / Puesta en marcha
1) Clonar el repositorio.
2) Firmware: copiar `CODIGO/firmware/credenciales_ejemplo.h` como `credenciales.h` dentro de cada carpeta de sketch y completar las redes WiFi (en orden de prioridad) y los datos del broker. Placa *ESP32 Dev Module*. Cargar `Rastrojero_Pruebas` en el ESP32 del chasis y `Control_Brazo_ESP32` en el del brazo.
3) Servidor:
   ```bash
   cd CODIGO/servidor/panel_rastrojero
   python -m venv venv
   venv\Scripts\activate
   pip install -r ../requirements.txt
   copy ..\credenciales_ejemplo.py credenciales.py
   python panel_rastrojero.py
   ```
   Completar `credenciales.py` con los datos del broker antes de ejecutar.
4) Abrir `http://localhost:5000`. En el celular, abrir `http://<IP-de-la-PC>:5000/cam`.

### Uso
- **Modo normal:** desde el panel, pestaña de misión: el carro sigue la línea, se detiene en la estación, lee el QR, se acerca a la caja, la toma y la deja en la caja trasera.
- **Calibración:** cada pestaña del panel ajusta sus parámetros en vivo (ruedas, línea, servo del ultrasonido, brazo y cámara). "Guardar" los persiste en la PC y "Exportar" genera los `config_*.h` para dejarlos fijos en el firmware.
- **Notas:** las credenciales no se suben al repositorio (`.gitignore`). Ajustar los bucks en vacío antes de conectar cargas (ver el esquemático).

### Troubleshooting
- **Problema:** los ESP32 se reinician al arrancar los motores y mover el brazo a la vez → **Solución:** el riel de 12 V cae; revisar el XL4015 #1 y el escalonado de arranque (`kick_paso`).
- **Problema:** el carro gira para el lado equivocado al corregir la línea → **Solución:** activar "Espejar sensores" en el panel.
- **Problema:** el ESP32 no conecta → **Solución:** solo redes de 2,4 GHz; revisar el SSID exacto en `credenciales.h` (en iPhone, activar "Maximizar compatibilidad").

---

## Tecnologías utilizadas
- **Robótica / Control:** 2 × ESP32, cinemática inversa, control de servos y paso a paso.
- **Electrónica:** L298N, A4988, AS5600, TCRT5000, HC-SR04, convertidores XL4015/XL4016, BMS 5S.
- **Programación:** C/C++ (Arduino), Python, HTML/JavaScript.
- **Plataformas / Tools:** MQTT (HiveMQ Cloud), Flask, OpenCV, KiCad, CadQuery, SolidWorks / Onshape, Bambu Studio.
- **Visión artificial:** lectura de QR y detección de la caja por color con estimación de pose.

---

## Listado de componentes

| Componente | Cantidad | Modelo / Especificación | Función |
|---|---:|---|---|
| Microcontrolador | 2 | ESP32 (DevKit 32/38 pines) | Control del chasis y del brazo |
| Driver de motores DC | 2 | L298N | Tracción de las 4 ruedas |
| Motorreductor | 4 | 12 V, 100 rpm | Tracción |
| Rueda | 4 | Mecanum Ø60 × 30 mm | Movimiento omnidireccional |
| Motor paso a paso | 1 | NEMA 17 | Base del brazo (*direct drive*) |
| Driver paso a paso | 1 | Pololu A4988 (1/8 de paso) | Control del NEMA 17 |
| Encoder magnético | 1 | AS5600 (I2C 0x36) | Homing y lazo cerrado de la base |
| Servo | 2 | TowerPro MG946R (13 kg·cm) | Hombro y codo |
| Servo | 1 | S3003 | Gripper |
| Servo | 1 | SG90 | Giro del ultrasonido |
| Sensor ultrasónico | 1 | HC-SR04 | Detección de obstáculos |
| Módulo IR | 1 | TCRT5000 × 5 (3 en uso) | Seguimiento de línea y marcas |
| Display | 1 | LCD 16 × 2 I2C (PCF8574) | Estado de los ESP32 |
| Batería | 1 | Li-ion 5S 21 V ~40 Wh con BMS | Alimentación |
| Convertidor DC-DC | 2 | XL4015 | Rieles de 12 V y 5 V |
| Convertidor DC-DC | 1 | XL4016 | Riel de 6 V de los servos |
| Regulador lineal | 1 | AMS1117-3.3 | Riel de 3,3 V |
| Fusible | 1 | 10 A | Protección del pack |
| Celular | 1 | Moto G31 | Cámara (QR y visión) |
| Piezas impresas | — | PLA, ~28 h de impresión | Carrocería, soportes y brazo |

---

## Esquemáticos / Planos
- Esquemático eléctrico completo (KiCad, rev 2.0) → `PLANOS/electronica/rastrobot.kicad_pro`
- Esquemático en PDF → `PLANOS/electronica/Esquematico_Rastrobot_2026-12-02.pdf`
- Diagrama de rieles y señales → `PLANOS/electronica/Esquema_conexiones_2026-12-02.html`
- Modelos 3D (STL / STEP / scripts) → `PLANOS/modelos/` (detalle de piezas en `PLANOS/modelos/README.md`)
- Notas de diseño (acople del NEMA, gripper) → `PLANOS/notas/`

---

## Fotos / Videos
- Fotos y video de demostración → `MULTIMEDIA/`

---

## Estructura del repositorio
- `CODIGO/` — Código fuente: firmware de los ESP32 (`firmware/`) y servidor/panel web (`servidor/`).
- `MULTIMEDIA/` — Imágenes y videos.
- `PLANOS/` — Esquemáticos, modelos 3D y notas de diseño.
- `DATASHEET/` — Hojas de datos y especificaciones.
- `INFORMES/` — Brief, presentación, propuestas, Gantt, informes y manuales.

---

## Autor
**TORANZO, Lucas Martín**

---

## Licencia
Uso académico — Facultad de Ingeniería, Universidad Nacional de Lomas de Zamora.

---

## About (descripción corta del repositorio)

**PF — Rastrobot — FI-UNLZ — 2025 1C — Toranzo**
