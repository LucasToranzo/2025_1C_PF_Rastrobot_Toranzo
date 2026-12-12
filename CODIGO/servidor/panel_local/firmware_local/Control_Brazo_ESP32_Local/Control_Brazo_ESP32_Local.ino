/* ============================================================
   Control_Brazo_ESP32.ino  -  Firmware del BRAZO (ESP32 #2)
   ------------------------------------------------------------
   Se maneja desde el panel web (panel_rastrojero.py, pestaña Brazo).
   Todos los valores ajustables (geometría, NEMA, encoder, servos) viven
   en config_brazo.h y se cambian EN VIVO desde el panel (quedan en RAM).
   Para dejarlos fijos: panel -> Parámetros -> "config_brazo.h",
   reemplazar el archivo en esta carpeta y volver a flashear.

   PINOUT
     A4988   : STEP=25  DIR=26  ENABLE=27 (LOW = habilitado)
               MS1/MS2 a VDD, MS3 a GND (1/8 de paso)  - RESET puenteado con SLEEP
     Servos  : hombro=4  codo=18  gripper=19   (señal; GND común con el ESP32)
     AS5600  : SDA=21  SCL=22  (0x36)  VCC=3.3V  DIR=GND
     LCD I2C : SDA=21  SCL=22  (mismo bus que el AS5600; 0x27/0x3F, se detecta sola)  VCC=5V
               OJO: sacar las pull-up del módulo (van a 5V) o usar conversor de nivel

   PANTALLA (27/11) - archivo lcd_i2c.h en esta carpeta, tamaño en LCD_COLS / LCD_ROWS
     Arranque: bienvenida -> "Conectando WiFi" -> estado.
     16x2:  fila 0 = "B:OK C:OK LINEA"  (B = brazo, C = carro: OK = WiFi+broker,
                                         WF = solo WiFi, -- = sin conexión, ?? = no se sabe)
            fila 1 = mensajes de los 2 ESP con scroll ("B>..." brazo, "C>..." carro)
     20x4:  estado / modo del carro / tarea del brazo / mensajes
     El carro no se toca: se lo da por conectado mientras llegue su telemetría
     (robot/telemetria, cada 250 ms) y sus mensajes salen de robot/evento.
     I2C bajado a 100 kHz (el PCF8574 de la LCD no soporta 400 kHz).
     Comando de prueba: {"c":"lcd","texto":"hola"}  /  {"c":"lcd","reinit":1}

   LIBRERIAS: PubSubClient, ArduinoJson, AccelStepper (core ESP32 2.x o 3.x)

   GEOMETRIA (todo en mm, ver panel):
     Origen = el CERO DE Z que se elija (hoy: superficie de las tarimas, 120 mm sobre el
     piso real), justo debajo del eje del NEMA. Z hacia arriba.
     X = dirección del brazo con la base en 0 grados, Y = base a +90 (antihorario visto de arriba).
       br_h_suelo   : cero de Z -> base (cara inferior) del NEMA
       br_h_nema    : base del NEMA -> cara donde apoya el brazo (alto NEMA + acople/plato)
       br_dx_hombro : eje del NEMA -> eje del servo hombro, en horizontal
       br_dz_hombro : cara de apoyo -> eje del servo hombro, en vertical
       br_eslabon1  : eje hombro -> eje codo
       br_eslabon2  : eje codo -> punto de agarre de la pinza
       br_dy_pinza  : corrimiento LATERAL del punto de agarre respecto del eje del NEMA
                      (con la base en 0: + = hacia +Y, la izquierda del robot)

   CONVENCION DE ANGULOS DE LOS SERVOS
     q1 = ángulo del eslabón 1 sobre la horizontal (0 = horizontal hacia afuera, 90 = vertical)
     q2 = ángulo del eslabón 2 respecto del 1 (0 = alineados, + = dobla hacia arriba)
     servo_hombro = br_hom_cero  + (br_hom_inv  ? -q1 : q1) * br_hom_r90 / 90
     servo_codo   = br_codo_cero + (br_codo_inv ? -q2 : q2) * br_codo_r90 / 90
     (br_*_r90 = grados de servo que hacen girar 90° reales; 90 = servo exacto)
     Los servos se manejan con decimales de grado (la cinemática no redondea a grados enteros).
     Si la solución preferida (br_codo_arriba) queda fuera de límites, se prueba la otra.
     br_alcance: llegar DE FRENTE (base mirando al punto) o POR ATRÁS (base girada 180° y el
     brazo estirado hacia atrás, usando el otro lado del recorrido del codo).
       0 = auto, de frente primero | 3 = auto, por atrás primero | 1 = solo de frente | 2 = solo por atrás

   MOVIMIENTO COORDINADO
     En 'xyz', 'articular' y 'home' la base, el hombro y el codo ARRANCAN Y LLEGAN JUNTOS:
     se calcula el tiempo del eje más lento y los demás se frenan para tardar lo mismo.

   TRAYECTORIA SEGURA (pasar por home)
     Si un 'xyz' tiene que girar la base, no va en línea recta: 1) sube hombro y codo a
     home (brazo vertical), 2) gira la base con el brazo vertical, 3) baja al punto.
     Así nunca barre la carrocería girando con el brazo estirado.
     Si la base no gira (|dif| < 1 grado) o se manda "directo":1, va directo (coordinado).
     'home' también sube primero y después gira la base a 0.
     Antes de bajar se verifica con el encoder que la base llegó (si no, se queda en home).
     Cualquier otro comando de movimiento o STOP cancela la secuencia.

   TAREAS (secuencias de pasos, se validan TODOS los puntos antes de mover nada)
     agarrar {x,y,z}  : abre -> encima del punto (z + br_aprox_dz) -> baja -> cierra -> sube -> home
     dejar {n}        : aproximación de la caja n -> baja al punto de la caja -> abre -> sube -> home
     tomar_caja {n}   : abre -> aproximación de la caja n -> baja -> cierra -> sube -> home
     Las posiciones de caja (hasta 3) son parámetros: br_cajaN_a{x,y,z} (aproximación) y br_cajaN_{x,y,z}.

   ENCODER Y LAZO CERRADO
     El AS5600 es absoluto (1 vuelta): al arrancar, la posición del NEMA se toma
     del encoder. Con br_lazo=1, al terminar cada movimiento de la base se lee el
     encoder y se corrige (hasta 3 veces) si el error supera br_tol_x10 décimas de grado.

   TOPICOS MQTT
     robot/brazo/cmd             <- comandos (ver callback)
     robot/brazo/config          <- {"set":{...}} / {"get":1}
     robot/brazo/config/actual   -> {"p":{...}}
     robot/brazo/telemetria      -> estado cada 200 ms
     robot/brazo_estado          -> eventos (texto)

   SEGURIDAD
     - Arranca con el driver DESHABILITADO (EN=HIGH) y los servos SIN señal.
     - Los servos se energizan desde el panel, de a uno, directo a la posición home.
     - Sin WiFi/MQTT: la base frena y los servos se quedan donde están (no se
       sueltan, para que el brazo no se caiga).
   ============================================================ */

#include <WiFi.h>
#include <WiFiClient.h>  // versión local: MQTT sin TLS
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <AccelStepper.h>
#include <math.h>
#include "config_brazo.h"

#define LCD_COLS 16  // 20 si la pantalla es de 20x4
#define LCD_ROWS 2   // 4 si la pantalla es de 20x4
#include "lcd_i2c.h"
#include "credenciales.h"
#include "wifi_redes.h"
#include "mqtt_local.h"  // versión local: host y puerto del broker en la PC

#define DEBUG_SERIAL true
#if DEBUG_SERIAL
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...)
#endif

// ============================================================
// PINES
// ============================================================
#define PIN_STEP 25
#define PIN_DIR 26
#define PIN_EN 27  // LOW = driver habilitado
#define PIN_HOMBRO 4
#define PIN_CODO 18
#define PIN_GRIPPER 19
#define PIN_SDA 21
#define PIN_SCL 22
#define AS5600_ADDR 0x36

#define SERVO_FREQ 50
#define SERVO_RES 16

// ============================================================
// WiFi / MQTT
// ============================================================
// Claves en credenciales.h (no se sube a GitHub). Redes WiFi: ver wifi_redes.h
const char* mqtt_server = MQTT_HOST;
const int mqtt_port = MQTT_PORT;
const char* mqtt_user = MQTT_USER;
const char* mqtt_pass = MQTT_PASS;

const char* T_CMD = "robot/brazo/cmd";
const char* T_CONFIG = "robot/brazo/config";
const char* T_CONFIG_ACTUAL = "robot/brazo/config/actual";
const char* T_TELEMETRIA = "robot/brazo/telemetria";
const char* T_EVENTO = "robot/brazo_estado";
// Del carro (solo se escuchan para la pantalla)
const char* T_CARRO_TELEM = "robot/telemetria";
const char* T_CARRO_EVENTO = "robot/evento";
const unsigned long CARRO_TIMEOUT = 2000;  // sin telemetría por este tiempo = carro desconectado

const unsigned long TIMEOUT_WIFI = 15000;
const unsigned long PERIODO_TELEMETRIA = 200;
const unsigned long PERIODO_ENCODER = 25;

WiFiClient espClient;  // versión local: sin TLS
PubSubClient client(espClient);

// ============================================================
// PARAMETROS (generados desde config_brazo.h)
// ============================================================
enum ParamId {
#define X(n, v) PI_##n,
  PARAMS_BRAZO(X)
#undef X
    P_COUNT
};
int P[P_COUNT] = {
#define X(n, v) v,
  PARAMS_BRAZO(X)
#undef X
};
const char* const P_NOMBRE[P_COUNT] = {
#define X(n, v) #n,
  PARAMS_BRAZO(X)
#undef X
};
#define PR(n) (P[PI_##n])

#if ARDUINOJSON_VERSION_MAJOR >= 7
JsonDocument docIn;
#else
StaticJsonDocument<1536> docIn;
#endif

// Tipos usados en firmas de funciones: tienen que estar ANTES de la primera función
// (el Arduino IDE genera los prototipos arriba de todo).
struct Angulos {
  float base;
  float hombro;
  float codo;
  bool otraSolucion;  // true = se usó la solución de codo contraria a br_codo_arriba
  bool porAtras;      // true = base girada 180° y el brazo estirado hacia atrás
};

bool pubConfigPendiente = false;
unsigned long tUltTelemetria = 0;
unsigned long tUltEncoder = 0;

void evento(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

// ============================================================
// PWM compatible core 2.x y 3.x
// ============================================================
void pwmInit(int pin, int canal, int freq, int res) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, freq, res, canal);
#else
  ledcSetup(canal, freq, res);
  ledcAttachPin(pin, canal);
#endif
}

void pwmWrite(int pin, int canal, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)canal;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(canal, duty);
#endif
}

float envolver180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// ============================================================
// ENCODER AS5600
// ============================================================
struct {
  bool ok = false;    // responde por I2C
  bool iman = false;  // imán detectado
  uint8_t st = 0;     // registro STATUS
  uint8_t agc = 0;
  uint16_t raw = 0;   // 0..4095
  float deg = 0;      // ángulo de la base (con cero e inversión aplicados)
} enc;

bool as5600Leer(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)AS5600_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

float rawAGrados(uint16_t raw) {
  float d = ((int)raw - PR(br_enc_cero)) * 360.0f / 4096.0f;
  if (PR(br_enc_inv)) d = -d;
  return envolver180(d);
}

// Devuelve true si la lectura es válida (I2C ok + imán detectado)
bool encLeer() {
  uint8_t st = 0, agc = 0, b[2] = { 0, 0 };
  bool ok = as5600Leer(0x0B, &st, 1) && as5600Leer(0x0C, b, 2) && as5600Leer(0x1A, &agc, 1);
  enc.ok = ok;
  if (!ok) {
    enc.iman = false;
    return false;
  }
  enc.st = st;
  enc.agc = agc;
  enc.iman = (st & 0x20) != 0;
  enc.raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
  enc.deg = rawAGrados(enc.raw);
  return enc.iman;
}

const char* encEstado() {
  if (!enc.ok) return "sin I2C";
  if (!(enc.st & 0x20)) return "sin iman";
  if (enc.st & 0x10) return "debil";
  if (enc.st & 0x08) return "fuerte";
  return "ok";
}

// Promedio de n lecturas (para medir parado). Devuelve NAN si falla.
float encPromedio(int n) {
  if (!encLeer()) return NAN;
  float ref = enc.deg, suma = 0;
  int ok = 0;
  for (int i = 0; i < n; i++) {
    if (encLeer()) {
      suma += envolver180(enc.deg - ref);
      ok++;
    }
    delay(2);
  }
  if (!ok) return NAN;
  return envolver180(ref + suma / ok);
}

// ============================================================
// NEMA (AccelStepper en una tarea propia para que MQTT no lo trabe)
// ============================================================
AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);
SemaphoreHandle_t mtxSt;
#define ST_LOCK() xSemaphoreTake(mtxSt, portMAX_DELAY)
#define ST_UNLOCK() xSemaphoreGive(mtxSt)

bool motorArmado = false;  // habilitado por el usuario
bool driverOn = false;     // estado real del pin ENABLE

float pasosPorGrado() {
  float v = (float)PR(br_pasos_vuelta) * PR(br_micro) * PR(br_rel_x100) / 100.0f / 360.0f;
  return v > 0.01f ? v : 0.01f;
}
long gradosAPasos(float g) {
  return lroundf(g * pasosPorGrado());
}
float pasosAGrados(long p) {
  return p / pasosPorGrado();
}

void stAplicarParams() {
  float spg = pasosPorGrado();
  ST_LOCK();
  stepper.setMaxSpeed(max(1, PR(br_vel_base)) * spg);
  stepper.setAcceleration(max(1, PR(br_acc_base)) * spg);
  stepper.setPinsInverted(PR(br_mot_inv) != 0, false, false);
  ST_UNLOCK();
}
// Velocidad máxima de la base para el próximo movimiento [grados/s]. 0 = la de br_vel_base
void stVelBase(float degPorSeg) {
  float v = (degPorSeg > 0 ? degPorSeg : (float)max(1, PR(br_vel_base))) * pasosPorGrado();
  if (v < 1.0f) v = 1.0f;
  ST_LOCK();
  stepper.setMaxSpeed(v);
  ST_UNLOCK();
}
void stMoverA(long p) {
  ST_LOCK();
  stepper.moveTo(p);
  ST_UNLOCK();
}
long stPos() {
  ST_LOCK();
  long p = stepper.currentPosition();
  ST_UNLOCK();
  return p;
}
long stObj() {
  ST_LOCK();
  long p = stepper.targetPosition();
  ST_UNLOCK();
  return p;
}
bool stEnMovimiento() {
  ST_LOCK();
  bool m = stepper.distanceToGo() != 0 || stepper.speed() != 0;
  ST_UNLOCK();
  return m;
}
// Fija la posición actual (y frena en seco)
void stFijarPos(long p) {
  ST_LOCK();
  stepper.setCurrentPosition(p);
  ST_UNLOCK();
}
void stFrenar() {
  ST_LOCK();
  stepper.setCurrentPosition(stepper.currentPosition());
  ST_UNLOCK();
}

void tareaStepper(void*) {
  for (;;) {
    bool mov = false;
    uint32_t t0 = millis();
    do {
      ST_LOCK();
      mov = stepper.run();
      ST_UNLOCK();
    } while (mov && millis() - t0 < 40);
    vTaskDelay(mov ? 1 : 4);  // deja correr al IDLE (watchdog)
  }
}

void driverPin(bool on) {
  digitalWrite(PIN_EN, on ? LOW : HIGH);
  driverOn = on;
}

bool sincronizarConEncoder(bool avisar) {
  float d = encPromedio(8);
  if (isnan(d)) {
    if (avisar) evento("no se puede sincronizar: encoder %s", encEstado());
    return false;
  }
  d = pasosAGrados(stPos()) + envolver180(d - pasosAGrados(stPos()));  // 24/11: cerca de ±180 no saltar al otro lado
  stFijarPos(gradosAPasos(d));
  if (avisar) evento("posicion sincronizada con el encoder: %.1f grados", d);
  return true;
}

// ---------------- tareas de la base ----------------
enum TareaBase { B_NADA, B_MOVIENDO, B_ASENTANDO, B_PRUEBA_MOV, B_PRUEBA_ASENTANDO };
const char* const TB_NOMBRE[] = { "-", "moviendo", "verificando", "prueba", "prueba" };
TareaBase tb = B_NADA;
float baseObj = 0;  // objetivo absoluto [grados]
int intentosLazo = 0;
bool lazoEsteMov = true;  // los 'pasos' crudos de calibración no se corrigen
float errPrevio = 0;
unsigned long tAsentar = 0;
float pruebaIni = 0, pruebaPedido = 0;

void baseFin() {
  tb = B_NADA;
  if (PR(br_apagar_reposo) && driverOn) driverPin(false);
}

// Prepara el driver para mover. false si no se puede.
bool basePreparar() {
  if (!motorArmado) {
    evento("NEMA deshabilitado: tocar 'Habilitar NEMA'");
    return false;
  }
  if (!driverOn) {
    sincronizarConEncoder(false);  // estuvo suelto: la posición real la da el encoder
    driverPin(true);
    delay(3);
  }
  return true;
}

// velDeg: velocidad máxima para este movimiento [grados/s]; 0 = br_vel_base
bool moverBaseA(float deg, bool libre, float velDeg) {
  if (!libre && (deg < PR(br_base_min) || deg > PR(br_base_max))) {
    evento("base %.1f fuera de limites [%d, %d]", deg, PR(br_base_min), PR(br_base_max));
    return false;
  }
  if (!basePreparar()) return false;
  baseObj = deg;
  intentosLazo = 0;
  lazoEsteMov = true;
  errPrevio = 0;
  stVelBase(velDeg);
  stMoverA(gradosAPasos(deg));
  tb = B_MOVIENDO;
  return true;
}

// Objetivo actual de la base (si está moviendo, el destino; si no, donde está)
float baseReferencia() {
  return pasosAGrados(stObj());
}

void iniciarPrueba(float grados) {
  if (!basePreparar()) return;
  float ini = encPromedio(8);
  if (isnan(ini)) {
    evento("prueba cancelada: encoder %s", encEstado());
    return;
  }
  pruebaIni = ini;
  pruebaPedido = grados;
  stVelBase(0);
  stMoverA(stPos() + gradosAPasos(grados));
  tb = B_PRUEBA_MOV;
  evento("prueba: girando %.1f grados (encoder inicial %.1f)", grados, ini);
}

void actualizarBase() {
  switch (tb) {
    case B_MOVIENDO:
      if (!stEnMovimiento()) {
        tAsentar = millis();
        tb = B_ASENTANDO;
      }
      break;

    case B_ASENTANDO: {
      if (millis() - tAsentar < 150) break;
      float real = encPromedio(6);
      if (isnan(real)) {
        evento("base en %.1f (encoder %s: sin verificar)", baseObj, encEstado());
        baseFin();
        break;
      }
      float err = envolver180(baseObj - real);
      if (!PR(br_lazo) || !lazoEsteMov) {
        evento("base: objetivo %.1f, encoder %.1f (error %.2f, sin correccion)", baseObj, real, err);
        baseFin();
        break;
      }
      if (fabsf(err) * 10.0f <= PR(br_tol_x10)) {
        evento("base OK: objetivo %.1f, encoder %.1f (error %.2f)", baseObj, real, err);
        baseFin();
        break;
      }
      if (fabsf(err) > 10.0f) {  // el lazo es para residuos chicos: un error grande es de configuración
        evento("base: objetivo %.1f pero el encoder marca %.1f (error %.1f): NO corrijo. Hacer la Prueba (sentido del encoder) y fijar el cero", baseObj, real, err);
        baseFin();
        break;
      }
      if (intentosLazo > 0 && fabsf(err) > fabsf(errPrevio) + 1.0f) {
        evento("la correccion EMPEORA el error (%.1f -> %.1f): encoder y motor cuentan al reves -> cambiar br_enc_inv", errPrevio, err);
        baseFin();
        break;
      }
      if (intentosLazo >= 3) {
        evento("base no llega tras 3 correcciones (error %.1f): revisar Vref, traba mecanica o iman", err);
        baseFin();
        break;
      }
      errPrevio = err;
      intentosLazo++;
      // 24/11: usar la posición real "desenvuelta" cerca del objetivo (baseObj - err). Con 'real' (envuelta a ±180)
      // un objetivo en 180 que se pasaba a 180.7 leía -179.3 y la corrección daba la vuelta entera.
      stFijarPos(gradosAPasos(baseObj - err));
      stVelBase(0);  // la corrección va a velocidad normal aunque el movimiento haya sido lento
      stMoverA(gradosAPasos(baseObj));
      evento("lazo: correccion %d de %.2f grados", intentosLazo, err);
      tb = B_MOVIENDO;
      break;
    }

    case B_PRUEBA_MOV:
      if (!stEnMovimiento()) {
        tAsentar = millis();
        tb = B_PRUEBA_ASENTANDO;
      }
      break;

    case B_PRUEBA_ASENTANDO: {
      if (millis() - tAsentar < 300) break;
      float fin = encPromedio(8);
      if (isnan(fin)) {
        evento("prueba: encoder %s al final", encEstado());
        baseFin();
        break;
      }
      float med = envolver180(fin - pruebaIni);
      float rel = (pruebaPedido != 0) ? med / pruebaPedido : 0;
      if (fabsf(med) < 0.5f)
        evento("prueba: el encoder NO detecto giro (%.2f). Iman flojo/lejos, o el motor no giro (Vref, cables)", med);
      else if (rel < 0)
        evento("prueba: pedido %.1f, encoder %.1f -> cuenta AL REVES: activar br_enc_inv (o desactivarlo)", pruebaPedido, med);
      else {
        evento("prueba: pedido %.1f, encoder %.1f, relacion %.3f%s", pruebaPedido, med, rel,
               fabsf(rel - 1.0f) > 0.03f ? " -> NO coincide: revisar MS1/MS2/MS3 (1/8), pasos por vuelta o pasos perdidos" : " -> OK");
        stFijarPos(gradosAPasos(fin));
      }
      baseFin();
      break;
    }

    default: break;
  }
}

// ============================================================
// SERVOS (LEDC directo, movimiento suave no bloqueante)
// ============================================================
enum { J_HOM = 0, J_CODO = 1, J_GRIP = 2 };
struct Junta {
  int pin;
  int canal;
  float act;  // posición que se le está mandando al servo [grados, con decimales]
  float obj;  // destino
  float vel;  // velocidad de este movimiento [grados/s]; 0 = la de br_vel
  float ini;  // posición al arrancar el movimiento (perfil suave)
  float T;    // duración del movimiento [s]
  unsigned long t0;  // millis() al arrancar
};
Junta J[3] = { { PIN_HOMBRO, 0, 90, 90, 0, 90, 0, 0 }, { PIN_CODO, 1, 90, 90, 0, 90, 0, 0 }, { PIN_GRIPPER, 2, 90, 90, 0, 90, 0, 0 } };
const char* const J_NOMBRE[3] = { "hombro", "codo", "gripper" };
bool servosOn = false;
int servoArranque = -1;  // energizado escalonado: índice del próximo servo
unsigned long tArranque = 0;
unsigned long tUltServo = 0;

float limJ(int i, float v) {
  switch (i) {
    case J_HOM: return constrain(v, (float)PR(br_hom_min), (float)PR(br_hom_max));
    case J_CODO: return constrain(v, (float)PR(br_codo_min), (float)PR(br_codo_max));
    default: {
      int a = PR(br_grip_abierto), c = PR(br_grip_cerrado);
      return constrain(v, (float)min(a, c), (float)max(a, c));
    }
  }
}

bool energizado(int i) {
  return servosOn && (servoArranque < 0 || i < servoArranque);
}

void servoPulso(int i, float deg) {
  float us = PR(br_us_min) + (PR(br_us_max) - PR(br_us_min)) * constrain(deg, 0.0f, 180.0f) / 180.0f;
  pwmWrite(J[i].pin, J[i].canal, (uint32_t)(us * 65535.0f / 20000.0f));
}
void servoSoltar(int i) {
  pwmWrite(J[i].pin, J[i].canal, 0);
}

void servosEncender() {
  J[J_HOM].act = J[J_HOM].obj = limJ(J_HOM, PR(br_home_hom));
  J[J_CODO].act = J[J_CODO].obj = limJ(J_CODO, PR(br_home_codo));
  J[J_GRIP].act = J[J_GRIP].obj = limJ(J_GRIP, PR(br_grip_abierto));
  for (int i = 0; i < 3; i++) J[i].vel = 0;
  servosOn = true;
  servoArranque = 0;
  tArranque = millis() - 1000;
  evento("energizando servos en home (hombro %.0f, codo %.0f, gripper %.0f)", J[0].obj, J[1].obj, J[2].obj);
}

void servosApagar() {
  servosOn = false;
  servoArranque = -1;
  for (int i = 0; i < 3; i++) servoSoltar(i);
}

void servosCongelar() {
  for (int i = 0; i < 3; i++) {
    J[i].obj = J[i].act;
    J[i].vel = 0;
  }
}

// 24/11: perfil suave (arranca y frena despacio, sin cambiar la duración del movimiento).
// La duración es la misma que a velocidad constante (distancia / vel), así base y servos siguen llegando juntos.
void perfilIniciar(int i) {
  float velDef = PR(br_vel) > 0 ? 1000.0f / PR(br_vel) : 0;
  float v = J[i].vel > 0 ? J[i].vel : velDef;
  J[i].ini = J[i].act;
  J[i].t0 = millis();
  J[i].T = (v > 0) ? fabsf(J[i].obj - J[i].act) / v : 0;
}

// vel: velocidad para este movimiento [grados/s]; 0 = la de br_vel
bool servoPedir(int i, float deg, float vel) {
  if (!servosOn) {
    evento("servos apagados: tocar 'Energizar servos'");
    return false;
  }
  float v = limJ(i, deg);
  if (fabsf(v - deg) > 0.05f) evento("%s limitado a %.1f (pedido %.1f)", J_NOMBRE[i], v, deg);
  if (fabsf(v - J[i].obj) > 0.05f) {  // mismo destino: no reiniciar el perfil (el panel reenvía el gripper en cada comando)
    J[i].obj = v;
    J[i].vel = vel;
    perfilIniciar(i);
  }
  return true;
}

void actualizarServos() {
  if (!servosOn) return;
  if (servoArranque >= 0) {  // de a uno para no tirar abajo la fuente
    if (millis() - tArranque >= 400) {
      servoPulso(servoArranque, J[servoArranque].act);
      servoArranque++;
      tArranque = millis();
      if (servoArranque >= 3) {
        servoArranque = -1;
        evento("servos energizados");
      }
    }
    return;
  }
  unsigned long ahora = millis();
  unsigned long dt = ahora - tUltServo;
  if (dt < 5) return;  // 200 Hz alcanza de sobra (el servo recibe 50 pulsos por segundo)
  tUltServo = ahora;
  if (dt > 100) {  // después de una pausa larga (WiFi) no pegar un salto: el perfil "se congela" esa pausa
    for (int i = 0; i < 3; i++) J[i].t0 += dt - 100;
  }
  for (int i = 0; i < 3; i++) {
    if (J[i].obj == J[i].act) continue;
    float u = (J[i].T > 0) ? (long)(ahora - J[i].t0) / 1000.0f / J[i].T : 1.0f;  // con signo: t0 puede quedar adelante tras una pausa
    if (u >= 1.0f) {
      J[i].act = J[i].obj;
      J[i].vel = 0;
    } else {
      if (u < 0) u = 0;
      float s = u * u * (3.0f - 2.0f * u);  // smoothstep: velocidad 0 al arrancar y al llegar
      J[i].act = J[i].ini + (J[i].obj - J[i].ini) * s;
    }
    servoPulso(i, J[i].act);
  }
}

// ============================================================
// MOVIMIENTO COORDINADO: base + hombro + codo llegan juntos
// ============================================================
// Tiempo [s] que tarda la base en girar d grados con velocidad v [grados/s] y aceleración a [grados/s2]
float tiempoBase(float d, float v, float a) {
  d = fabsf(d);
  if (d < 0.01f) return 0;
  if (d >= v * v / a) return d / v + v / a;  // perfil trapezoidal
  return 2.0f * sqrtf(d / a);                // triangular (no llega a la velocidad máxima)
}

// exigirBase: si la base no se puede mover (NEMA deshabilitado o fuera de límites) no mueve nada.
// Devuelve false si no arrancó.
bool moverCoordinado(bool usarBase, float base, bool usarHom, float hom, bool usarCodo, float codo, bool exigirBase) {
  bool moverB = usarBase && fabsf(base - baseReferencia()) > 0.05f;
  if (moverB && !motorArmado) {
    evento("NEMA deshabilitado: tocar 'Habilitar NEMA'%s", exigirBase ? " (no se mueve nada)" : "");
    if (exigirBase) return false;
    moverB = false;
  }
  if (moverB && (base < PR(br_base_min) || base > PR(br_base_max))) {
    evento("base %.1f fuera de limites [%d, %d]%s", base, PR(br_base_min), PR(br_base_max), exigirBase ? " (no se mueve nada)" : "");
    if (exigirBase) return false;
    moverB = false;
  }
  if ((usarHom || usarCodo) && !servosOn) {
    evento("servos apagados: tocar 'Energizar servos'");
    if (exigirBase) return false;
    usarHom = usarCodo = false;
  }

  float vServo = PR(br_vel) > 0 ? 1000.0f / PR(br_vel) : 0;  // grados/s; 0 = directo
  float vB = max(1, PR(br_vel_base)), aB = max(1, PR(br_acc_base));
  float dB = moverB ? fabsf(base - pasosAGrados(stPos())) : 0;
  float dH = 0, dC = 0;
  if (usarHom) {
    hom = limJ(J_HOM, hom);
    dH = fabsf(hom - J[J_HOM].act);
  }
  if (usarCodo) {
    codo = limJ(J_CODO, codo);
    dC = fabsf(codo - J[J_CODO].act);
  }

  // tiempo del eje más lento
  float T = tiempoBase(dB, vB, aB);
  if (vServo > 0) {
    if (dH / vServo > T) T = dH / vServo;
    if (dC / vServo > T) T = dC / vServo;
  }

  if (moverB) {
    float v = 0;  // 0 = velocidad normal
    if (T > 0.05f) {
      float disc = aB * aB * T * T - 4.0f * aB * dB;  // velocidad de crucero para que el trapecio dure T
      v = (disc > 0) ? (aB * T - sqrtf(disc)) / 2.0f : vB;
      v = constrain(v, 2.0f, vB);
    }
    if (!moverBaseA(base, false, v) && exigirBase) return false;
  }
  if (usarHom) servoPedir(J_HOM, hom, T > 0.05f ? dH / T : 0);
  if (usarCodo) servoPedir(J_CODO, codo, T > 0.05f ? dC / T : 0);
  return true;
}

// ============================================================
// TRAYECTORIA SEGURA: subir a home -> girar la base -> bajar
// ============================================================
enum Secuencia { SQ_NADA, SQ_SUBIR, SQ_GIRAR, SQ_BAJAR };
const char* const SQ_NOMBRE[] = { "-", "subiendo a home", "girando base", "bajando al punto" };
Secuencia sq = SQ_NADA;
float sqBase = 0, sqHom = 90, sqCodo = 90;

void seqCancelar() {
  if (sq != SQ_NADA) evento("trayectoria cancelada");
  sq = SQ_NADA;
}

bool servosLlegaron() {
  return J[J_HOM].act == J[J_HOM].obj && J[J_CODO].act == J[J_CODO].obj;
}

// Arranca la secuencia. Valida todo ANTES de mover nada.
bool seqIniciar(float base, float hom, float codo) {
  if (!servosOn) {
    evento("servos apagados: no se mueve");
    return false;
  }
  if (!motorArmado) {
    evento("NEMA deshabilitado: tocar 'Habilitar NEMA' (no se mueve nada)");
    return false;
  }
  if (base < PR(br_base_min) || base > PR(br_base_max)) {
    evento("base %.1f fuera de limites [%d, %d] (no se mueve nada)", base, PR(br_base_min), PR(br_base_max));
    return false;
  }
  sqBase = base;
  sqHom = hom;
  sqCodo = codo;
  sq = SQ_SUBIR;
  moverCoordinado(false, 0, true, PR(br_home_hom), true, PR(br_home_codo), false);
  evento("trayectoria: 1/3 subiendo a home");
  return true;
}

void actualizarSecuencia() {
  switch (sq) {
    case SQ_SUBIR:
      if (!servosLlegaron()) break;
      if (!moverBaseA(sqBase, false, 0)) {
        evento("trayectoria: la base no pudo girar, queda en home");
        sq = SQ_NADA;
        break;
      }
      evento("trayectoria: 2/3 girando base a %.1f", sqBase);
      sq = SQ_GIRAR;
      break;

    case SQ_GIRAR: {
      if (tb != B_NADA || stEnMovimiento()) break;  // espera también las correcciones del lazo
      float real = encPromedio(4);
      if (!isnan(real) && fabsf(envolver180(sqBase - real)) > 5.0f) {
        evento("trayectoria: la base quedo en %.1f (pedido %.1f): NO bajo, queda en home", real, sqBase);
        sq = SQ_NADA;
        break;
      }
      moverCoordinado(false, 0, true, sqHom, true, sqCodo, false);
      evento("trayectoria: 3/3 bajando (hombro %.1f, codo %.1f)", sqHom, sqCodo);
      sq = SQ_BAJAR;
      break;
    }

    case SQ_BAJAR:
      if (!servosLlegaron()) break;
      evento("trayectoria: en el punto");
      sq = SQ_NADA;
      break;

    default: break;
  }
}

// ============================================================
// TAREAS: cola de pasos (mover a XYZ, pinza, home)
// ============================================================
enum TipoPaso { P_XYZ, P_XYZ_DIRECTO, P_GRIP, P_HOME };
struct Paso {
  uint8_t tipo;
  float x, y, z;  // P_XYZ / P_XYZ_DIRECTO
  float ang;      // P_GRIP
};
const int MAX_PASOS = 10;
Paso cola[MAX_PASOS];
int nPasos = 0, iPaso = 0;
bool colaActiva = false;
unsigned long tFinEspera = 0;
char colaNombre[24] = "";

bool irXYZ(float x, float y, float z, bool forzarDirecto);  // definida más abajo (usa la IK)
void irHome();

void colaCancelar() {
  if (colaActiva) evento("tarea '%s' cancelada (paso %d de %d)", colaNombre, iPaso, nPasos);
  colaActiva = false;
  nPasos = iPaso = 0;
}

bool brazoQuieto() {
  return sq == SQ_NADA && tb == B_NADA && !stEnMovimiento() && servosLlegaron() && J[J_GRIP].act == J[J_GRIP].obj;
}

void actualizarCola() {
  if (!colaActiva) return;
  if (!brazoQuieto() || (long)(millis() - tFinEspera) < 0) return;
  if (iPaso >= nPasos) {
    evento("tarea '%s' terminada", colaNombre);
    colaActiva = false;
    return;
  }
  Paso& p = cola[iPaso++];
  bool ok = true;
  switch (p.tipo) {
    case P_XYZ: ok = irXYZ(p.x, p.y, p.z, false); break;
    case P_XYZ_DIRECTO: ok = irXYZ(p.x, p.y, p.z, true); break;
    case P_GRIP:
      ok = servoPedir(J_GRIP, p.ang, 0);
      tFinEspera = millis() + (unsigned long)max(0, PR(br_grip_espera));
      break;
    case P_HOME: irHome(); break;
  }
  if (!ok) {
    evento("tarea '%s' abortada en el paso %d de %d", colaNombre, iPaso, nPasos);
    colaActiva = false;
  }
}

// ============================================================
// CINEMATICA INVERSA
// ============================================================
//  - prueba llegar de frente y por atrás, en el orden que dice br_alcance
//  - para cada una prueba las dos soluciones de codo (primero br_codo_arriba)
//  - corrimiento lateral de la pinza (br_dy_pinza): se compensa girando la base
//  - ángulos de servo con decimales
bool ikCalcular(float x, float y, float z, Angulos& a, char* err, size_t n) {
  float L1 = PR(br_eslabon1), L2 = PR(br_eslabon2);
  float H = PR(br_h_suelo) + PR(br_h_nema) + PR(br_dz_hombro);
  float dy = PR(br_dy_pinza);
  float rt = hypotf(x, y);
  bool enEje = (rt < 1.0f && fabsf(dy) < 0.5f);
  if (!enEje && rt <= fabsf(dy)) {
    snprintf(err, n, "demasiado cerca del eje del NEMA (la pinza esta corrida %.0f mm de costado)", dy);
    return false;
  }
  float rp = sqrtf(fmaxf(0.0f, rt * rt - dy * dy));
  float phi = atan2f(y, x);
  int orden[2] = { 1, -1 };
  int nModos = 2;
  switch (PR(br_alcance)) {
    case 1: nModos = 1; break;                                 // solo de frente
    case 2: orden[0] = -1; nModos = 1; break;                  // solo por atrás
    case 3: orden[0] = -1; orden[1] = 1; break;                // auto, por atrás primero
    default: break;                                            // auto, de frente primero
  }
  float sh = PR(br_hom_inv) ? -1.0f : 1.0f, sc = PR(br_codo_inv) ? -1.0f : 1.0f;
  sh *= PR(br_hom_r90) / 90.0f;   // escala real de cada servo (grados de servo por grado real)
  sc *= PR(br_codo_r90) / 90.0f;
  const float TOL = 0.05f;
  bool hayErr = false;
  for (int m = 0; m < nModos; m++) {
    int sgn = orden[m];
    float base = enEje ? baseReferencia() : envolver180(degrees(phi - atan2f(dy, sgn * rp)));
    float r = sgn * rp - PR(br_dx_hombro);
    float zr = z - H;
    float D = hypotf(r, zr);
    if (D > L1 + L2 || D < fabsf(L1 - L2)) {
      if (!hayErr) snprintf(err, n, "fuera de alcance: el punto esta a %.0f mm del hombro (alcance %.0f..%.0f)", D, fabsf(L1 - L2), L1 + L2);
      hayErr = true;
      continue;
    }
    if (base < PR(br_base_min) - TOL || base > PR(br_base_max) + TOL) {
      if (!hayErr) snprintf(err, n, "base %.1f fuera de limites [%d, %d]", base, PR(br_base_min), PR(br_base_max));
      hayErr = true;
      continue;
    }
    float c2 = constrain((r * r + zr * zr - L1 * L1 - L2 * L2) / (2.0f * L1 * L2), -1.0f, 1.0f);
    float q2abs = acosf(c2);
    for (int k = 0; k < 2; k++) {
      bool arriba = (PR(br_codo_arriba) != 0) != (k == 1);
      // codo arriba = codo por encima de la recta hombro-punto: de frente es q2<0, por atrás q2>0
      float q2 = arriba ? -sgn * q2abs : sgn * q2abs;
      float q1 = atan2f(zr, r) - atan2f(L2 * sinf(q2), L1 + L2 * cosf(q2));
      float hom = roundf((PR(br_hom_cero) + sh * envolver180(degrees(q1))) * 10.0f) / 10.0f;
      float codo = roundf((PR(br_codo_cero) + sc * degrees(q2)) * 10.0f) / 10.0f;
      if (hom < PR(br_hom_min) - TOL || hom > PR(br_hom_max) + TOL) {
        if (!hayErr) snprintf(err, n, "hombro %.1f fuera de limites [%d, %d]", hom, PR(br_hom_min), PR(br_hom_max));
        hayErr = true;
        continue;
      }
      if (codo < PR(br_codo_min) - TOL || codo > PR(br_codo_max) + TOL) {
        if (!hayErr) snprintf(err, n, "codo %.1f fuera de limites [%d, %d]", codo, PR(br_codo_min), PR(br_codo_max));
        hayErr = true;
        continue;
      }
      a.base = base;
      a.hombro = hom;
      a.codo = codo;
      a.otraSolucion = (k == 1);
      a.porAtras = (sgn < 0) && !enEje;
      return true;
    }
  }
  return false;  // err quedó con el primer motivo
}

// ============================================================
// MQTT: eventos, telemetria, config
// ============================================================
void evento(const char* fmt, ...) {
  char buf[200];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  LOG("[EV] %s\n", buf);
  if (client.connected()) client.publish(T_EVENTO, buf);
  lcd::mensaje("B>", buf);
}

void publicarTelemetria() {
  char encS[16];
  if (enc.ok && enc.iman) snprintf(encS, sizeof(encS), "%.1f", enc.deg);
  else strcpy(encS, "null");
  long p = stPos(), po = stObj();
  char buf[420];
  snprintf(buf, sizeof(buf),
           "{\"mot\":%d,\"drv\":%d,\"sv\":%d,\"mov\":%d,\"p\":%ld,\"po\":%ld,\"b\":%.1f,\"bo\":%.1f,"
           "\"enc\":%s,\"raw\":%u,\"mag\":\"%s\",\"agc\":%u,\"h\":%.1f,\"c\":%.1f,\"g\":%.1f,\"t\":\"%s\","
           "\"rssi\":%d,\"up\":%lu,\"heap\":%u}",
           motorArmado, driverOn, servosOn, (p != po) ? 1 : 0, p, po, pasosAGrados(p), pasosAGrados(po),
           encS, (unsigned)enc.raw, encEstado(), (unsigned)enc.agc, J[0].act, J[1].act, J[2].act, colaActiva ? colaNombre : (sq != SQ_NADA ? SQ_NOMBRE[sq] : TB_NOMBRE[tb]),
           WiFi.RSSI(), millis() / 1000, (unsigned)ESP.getFreeHeap());
  client.publish(T_TELEMETRIA, buf);
}

// Calcula la IK y arranca el movimiento (trayectoria segura si la base gira). false = no se movió.
bool irXYZ(float x, float y, float z, bool forzarDirecto) {
  Angulos a;
  char err[120];
  if (!ikCalcular(x, y, z, a, err, sizeof(err))) {
    evento("IK (%.0f, %.0f, %.0f): %s", x, y, z, err);
    return false;
  }
  evento("IK (%.0f, %.0f, %.0f) -> base %.1f, hombro %.1f, codo %.1f%s%s", x, y, z, a.base, a.hombro, a.codo,
         a.porAtras ? " (por atras)" : "", a.otraSolucion ? " (otra solucion de codo)" : "");
  if (!servosOn) {
    evento("servos apagados: no se mueve");
    return false;
  }
  bool directo = forzarDirecto || fabsf(a.base - baseReferencia()) < 1.0f;
  if (directo) return moverCoordinado(true, a.base, true, a.hombro, true, a.codo, true);
  return seqIniciar(a.base, a.hombro, a.codo);
}

void irHome() {
  if (servosOn && motorArmado && fabsf(baseReferencia()) >= 1.0f) {
    seqIniciar(0.0f, PR(br_home_hom), PR(br_home_codo));  // sube primero, después gira a 0
  } else {
    moverCoordinado(motorArmado, 0.0f, servosOn, PR(br_home_hom), servosOn, PR(br_home_codo), false);
  }
}

// Posición de caja n (1..3): a = aproximación, d = punto donde deja/agarra
bool cajaPuntos(int n, float* a, float* d) {
  if (n < 1 || n > 3 || n > PR(br_caja_n)) {
    evento("caja %d no configurada (posiciones en uso: %d)", n, PR(br_caja_n));
    return false;
  }
  const int ia[3][6] = {
    { PI_br_caja1_ax, PI_br_caja1_ay, PI_br_caja1_az, PI_br_caja1_x, PI_br_caja1_y, PI_br_caja1_z },
    { PI_br_caja2_ax, PI_br_caja2_ay, PI_br_caja2_az, PI_br_caja2_x, PI_br_caja2_y, PI_br_caja2_z },
    { PI_br_caja3_ax, PI_br_caja3_ay, PI_br_caja3_az, PI_br_caja3_x, PI_br_caja3_y, PI_br_caja3_z },
  };
  for (int i = 0; i < 3; i++) {
    a[i] = P[ia[n - 1][i]];
    d[i] = P[ia[n - 1][i + 3]];
  }
  return true;
}

void pasoXYZ(uint8_t tipo, float x, float y, float z) {
  if (nPasos >= MAX_PASOS) return;
  cola[nPasos++] = { tipo, x, y, z, 0 };
}
void pasoGrip(float ang) {
  if (nPasos >= MAX_PASOS) return;
  cola[nPasos++] = { P_GRIP, 0, 0, 0, ang };
}
void pasoHome() {
  if (nPasos >= MAX_PASOS) return;
  cola[nPasos++] = { P_HOME, 0, 0, 0, 0 };
}

// Valida todos los puntos de la cola con la IK y la arranca. Si alguno no entra, no se mueve nada.
void colaIniciar(const char* nombre) {
  strncpy(colaNombre, nombre, sizeof(colaNombre) - 1);
  colaNombre[sizeof(colaNombre) - 1] = 0;
  if (!servosOn || !motorArmado) {
    evento("tarea '%s': %s", colaNombre, !servosOn ? "servos apagados" : "NEMA deshabilitado");
    nPasos = 0;
    return;
  }
  for (int i = 0; i < nPasos; i++) {
    if (cola[i].tipo != P_XYZ && cola[i].tipo != P_XYZ_DIRECTO) continue;
    Angulos a;
    char err[120];
    if (!ikCalcular(cola[i].x, cola[i].y, cola[i].z, a, err, sizeof(err))) {
      evento("tarea '%s': el punto %d (%.0f, %.0f, %.0f) no entra: %s. No se mueve nada.", colaNombre, i + 1,
             cola[i].x, cola[i].y, cola[i].z, err);
      nPasos = 0;
      return;
    }
  }
  iPaso = 0;
  tFinEspera = 0;
  colaActiva = true;
  evento("tarea '%s': %d pasos", colaNombre, nPasos);
}

void publicarConfig() {
  String s;
  s.reserve(2000);
  s = "{\"p\":{";
  for (int i = 0; i < P_COUNT; i++) {
    if (i) s += ',';
    s += '"';
    s += P_NOMBRE[i];
    s += "\":";
    s += P[i];
  }
  s += "}}";
  if (!client.publish(T_CONFIG_ACTUAL, s.c_str())) LOG("[MQTT] config demasiado grande (%d bytes)\n", s.length());
}

int buscarParam(const char* nombre) {
  for (int i = 0; i < P_COUNT; i++)
    if (strcmp(nombre, P_NOMBRE[i]) == 0) return i;
  return -1;
}

// Frena la base y deja los servos donde están (no los suelta)
void pararTodo() {
  sq = SQ_NADA;
  colaActiva = false;
  stFrenar();
  tb = B_NADA;
  servosCongelar();
}

// ============================================================
// PANTALLA LCD (estado de los 2 ESP + mensajes)
// ============================================================
unsigned long tCarroVisto = 0;  // última telemetría del carro (0 = nunca)
char carroModo[12] = "";
char carroSub[12] = "";
bool carroOnline = false;
unsigned long tUltPantalla = 0;

// Saca el valor de "clave":"valor" de un JSON plano (sin parsear todo)
void jsonCampo(const char* js, const char* clave, char* out, size_t n) {
  char pat[16];
  snprintf(pat, sizeof(pat), "\"%s\":\"", clave);
  out[0] = 0;
  const char* p = strstr(js, pat);
  if (!p) return;
  p += strlen(pat);
  size_t i = 0;
  while (*p && *p != '"' && i + 1 < n) out[i++] = *p++;
  out[i] = 0;
}

void carroTelemetria(const byte* payload, unsigned int length) {
  static char t[400];
  unsigned int n = min(length, (unsigned int)(sizeof(t) - 1));
  memcpy(t, payload, n);
  t[n] = 0;
  jsonCampo(t, "m", carroModo, sizeof(carroModo));
  jsonCampo(t, "s", carroSub, sizeof(carroSub));
  tCarroVisto = millis();
  if (!tCarroVisto) tCarroVisto = 1;
}

const char* estBrazo() {
  if (WiFi.status() != WL_CONNECTED) return "--";
  return client.connected() ? "OK" : "WF";
}
const char* estCarro() {
  if (!client.connected()) return "??";  // sin broker no hay forma de saberlo
  return carroOnline ? "OK" : "--";
}

// Modo del carro en 6 letras
const char* carroCorto() {
  if (!carroOnline) return "";
  if (!strncmp(carroModo, "LINEA", 5)) {
    if (!strcmp(carroSub, "EN_MARCA")) return "MARCA";
    if (!strcmp(carroSub, "OBSTACULO")) return "OBSTAC";
    if (!strcmp(carroSub, "ESQUIVANDO")) return "ESQUIV";
    return "LINEA";
  }
  if (!strcmp(carroModo, "SENSADO")) return "SENSOR";
  return carroModo;  // REPOSO, MANUAL, RUEDA
}

const char* brazoTarea() {
  if (colaActiva) return colaNombre;
  if (sq != SQ_NADA) return SQ_NOMBRE[sq];
  if (tb != B_NADA) return TB_NOMBRE[tb];
  if (!servosOn) return "servos off";
  return motorArmado ? "listo" : "NEMA off";
}

void pantallaActualizar() {
  bool bOk = client.connected();
  carroOnline = bOk && tCarroVisto && (millis() - tCarroVisto < CARRO_TIMEOUT);

  // avisos de conexión
  // (si el brazo está en el broker y llega telemetría del carro, están los 2 conectados)
  static bool prevCarro = false;
  if (!bOk) {
    prevCarro = false;  // sin broker no se anuncia nada del carro
  } else {
    if (carroOnline && !prevCarro) lcd::mensaje("", "Ambos ESP OK: WiFi + broker");
    if (!carroOnline && prevCarro) lcd::mensaje("", "Carro DESCONECTADO");
    prevCarro = carroOnline;
  }

  char l[LCD_COLS * 2 + 1];
#if LCD_ROWS >= 4
  snprintf(l, sizeof(l), "Brazo:%s  Carro:%s", estBrazo(), estCarro());
  lcd::texto(0, l);
  snprintf(l, sizeof(l), "Carro: %s", carroOnline ? carroCorto() : "-");
  lcd::texto(1, l);
  snprintf(l, sizeof(l), "Brazo: %s", brazoTarea());
  lcd::textoUtf8(2, l);
  lcd::tickMensajes(3);
#else
  snprintf(l, sizeof(l), "B:%s C:%s %-6.6s", estBrazo(), estCarro(), carroCorto());
  lcd::texto(0, l);
  lcd::tickMensajes(1);
#endif
}

// Pantalla fija de sistema (arranque / conectando): escribe ya, bloqueando unos ms
void pantallaFija(const char* l0, const char* l1) {
  lcd::textoUtf8(0, l0);
  lcd::textoUtf8(LCD_ROWS - 1, l1);
  for (int r = 1; r < LCD_ROWS - 1; r++) lcd::texto(r, "");
  lcd::volcar();
}

// ============================================================
// CALLBACK
// ============================================================
void callback(char* topic, byte* payload, unsigned int length) {
  // ---------------- del carro: solo para la pantalla ----------------
  if (strcmp(topic, T_CARRO_TELEM) == 0) {  // 4 veces por segundo: sin LOG
    carroTelemetria(payload, length);
    return;
  }
  if (strcmp(topic, T_CARRO_EVENTO) == 0) {
    char m[161];
    unsigned int k = min(length, (unsigned int)(sizeof(m) - 1));
    memcpy(m, payload, k);
    m[k] = 0;
    lcd::mensaje("C>", m);
    return;
  }

  static char msg[1536];
  unsigned int n = min(length, (unsigned int)(sizeof(msg) - 1));
  memcpy(msg, payload, n);
  msg[n] = 0;
  LOG("<<< %s  %s\n", topic, msg);

  if (deserializeJson(docIn, (const char*)msg, n)) {
    evento("JSON invalido en %s", topic);
    return;
  }

  // ---------------- configuración ----------------
  if (strcmp(topic, T_CONFIG) == 0) {
    if (docIn["set"].is<JsonObject>()) {
      float spgAntes = pasosPorGrado();
      float degAntes = pasosAGrados(stPos());
      int ceroAntes = PR(br_enc_cero), invAntes = PR(br_enc_inv);
      int ok = 0, mal = 0;
      for (JsonPair kv : docIn["set"].as<JsonObject>()) {
        int i = buscarParam(kv.key().c_str());
        if (i >= 0) {
          P[i] = kv.value().as<int>();
          ok++;
        } else {
          mal++;
          evento("param desconocido: %s", kv.key().c_str());
        }
      }
      stAplicarParams();
      if (fabsf(pasosPorGrado() - spgAntes) > 0.0001f) {  // cambió la escala pasos/grado
        stFrenar();
        tb = B_NADA;
        stFijarPos(gradosAPasos(degAntes));
      }
      if (PR(br_enc_cero) != ceroAntes || PR(br_enc_inv) != invAntes) {
        encLeer();
        if (tb == B_NADA) sincronizarConEncoder(true);
      }
      evento("config: %d parametros actualizados%s", ok, mal ? " (hay desconocidos)" : "");
    }
    pubConfigPendiente = true;
    return;
  }

  if (strcmp(topic, T_CMD) != 0) return;
  const char* c = docIn["c"] | "";
  if (strcmp(c, "lcd") == 0) {  // prueba de pantalla: no cancela nada
    if ((docIn["reinit"] | 0) != 0) {
      if (lcd::iniciar()) evento("LCD reiniciada (0x%02X)", lcd::addr);
      else evento("LCD no encontrada");
    }
    const char* tx = docIn["texto"] | "";
    if (*tx) lcd::mensaje("", tx);
    return;
  }

  if (strcmp(c, "gripper") != 0 && strcmp(c, "sync") != 0) {
    colaCancelar();
    seqCancelar();
  }

  if (strcmp(c, "stop") == 0) {
    pararTodo();
    evento("STOP");
    return;
  }

  if (strcmp(c, "motor") == 0) {
    bool on = (docIn["en"] | 0) != 0;
    if (on) {
      if (!sincronizarConEncoder(false)) evento("ATENCION: encoder %s, la posicion de la base no es confiable", encEstado());
      motorArmado = true;
      driverPin(true);
      evento("NEMA habilitado (base en %.1f grados)", pasosAGrados(stPos()));
    } else {
      stFrenar();
      tb = B_NADA;
      motorArmado = false;
      driverPin(false);
      evento("NEMA deshabilitado (bobinas sin corriente)");
    }
    return;
  }

  if (strcmp(c, "servos") == 0) {
    if ((docIn["en"] | 0) != 0) {
      if (!servosOn) servosEncender();
    } else {
      servosApagar();
      evento("servos sin señal (sueltos)");
    }
    return;
  }

  if (strcmp(c, "jog") == 0) {
    float g = docIn["grados"] | 0.0f;
    bool libre = (docIn["libre"] | 0) != 0;
    if (moverBaseA(baseReferencia() + g, libre, 0)) evento("jog %+.1f -> %.1f grados", g, baseObj);
    return;
  }

  if (strcmp(c, "pasos") == 0) {  // calibración: pasos crudos, sin límites
    long np = docIn["n"] | 0;
    if (!basePreparar()) return;
    baseObj = pasosAGrados(stObj() + np);
    intentosLazo = 0;
    lazoEsteMov = false;
    stVelBase(0);
    stMoverA(stObj() + np);
    tb = B_MOVIENDO;
    evento("%ld pasos (%.2f grados)", np, np / pasosPorGrado());
    return;
  }

  if (strcmp(c, "base") == 0) {
    float g = docIn["ang"] | 0.0f;
    if (moverBaseA(g, (docIn["libre"] | 0) != 0, 0)) evento("base a %.1f grados", g);
    return;
  }

  if (strcmp(c, "sync") == 0) {
    if (tb != B_NADA || stEnMovimiento()) {
      evento("no se sincroniza en movimiento");
      return;
    }
    sincronizarConEncoder(true);
    return;
  }

  if (strcmp(c, "prueba") == 0) {
    iniciarPrueba(docIn["grados"] | 90.0f);
    return;
  }

  if (strcmp(c, "gripper") == 0) {
    servoPedir(J_GRIP, docIn["ang"] | J[J_GRIP].obj, 0);
    return;
  }

  if (strcmp(c, "articular") == 0) {
    bool ub = !docIn["base"].isNull(), uh = !docIn["hombro"].isNull(), uc = !docIn["codo"].isNull();
    if (!docIn["gripper"].isNull() && servosOn) servoPedir(J_GRIP, docIn["gripper"].as<float>(), 0);
    moverCoordinado(ub, ub ? docIn["base"].as<float>() : 0.0f, uh, uh ? docIn["hombro"].as<float>() : 0.0f,
                    uc, uc ? docIn["codo"].as<float>() : 0.0f, false);
    return;
  }

  if (strcmp(c, "xyz") == 0) {
    float x = docIn["x"] | 0.0f, y = docIn["y"] | 0.0f, z = docIn["z"] | 0.0f;
    if (!irXYZ(x, y, z, (docIn["directo"] | 0) != 0)) return;
    if (!docIn["gripper"].isNull()) servoPedir(J_GRIP, docIn["gripper"].as<float>(), 0);
    return;
  }

  if (strcmp(c, "agarrar") == 0) {  // agarra un objeto en (x,y,z) y vuelve a home
    float x = docIn["x"] | 0.0f, y = docIn["y"] | 0.0f, z = docIn["z"] | 0.0f;
    float dz = PR(br_aprox_dz);
    // 29/11: "grip" opcional = ángulo de cierre para esta caja (lo calcula el server según el ancho que agarra),
    // para no forzar el servo cerrando hasta br_grip_cerrado cuando la caja es más ancha que la pinza cerrada.
    float g = docIn["grip"] | (float)PR(br_grip_cerrado);
    nPasos = 0;
    pasoGrip(PR(br_grip_abierto));
    pasoXYZ(P_XYZ, x, y, z + dz);
    pasoXYZ(P_XYZ_DIRECTO, x, y, z);
    pasoGrip(g);
    pasoXYZ(P_XYZ_DIRECTO, x, y, z + dz);
    pasoHome();
    colaIniciar("agarrar");
    return;
  }

  if (strcmp(c, "dejar") == 0 || strcmp(c, "tomar_caja") == 0) {
    bool dejar = strcmp(c, "dejar") == 0;
    int n = docIn["n"] | 1;
    float a[3], d[3];
    if (!cajaPuntos(n, a, d)) return;
    nPasos = 0;
    if (!dejar) pasoGrip(PR(br_grip_abierto));
    pasoXYZ(P_XYZ, a[0], a[1], a[2]);
    pasoXYZ(P_XYZ_DIRECTO, d[0], d[1], d[2]);
    pasoGrip(dejar ? PR(br_grip_abierto) : PR(br_grip_cerrado));
    pasoXYZ(P_XYZ_DIRECTO, a[0], a[1], a[2]);
    pasoHome();
    char nom[24];
    snprintf(nom, sizeof(nom), dejar ? "dejar en caja %d" : "tomar de caja %d", n);
    colaIniciar(nom);
    return;
  }

  if (strcmp(c, "home") == 0) {
    irHome();
    evento("home");
    return;
  }

  evento("comando desconocido: %s", c);
}

// ============================================================
// WIFI / MQTT
// ============================================================
void wifiLcdProbando(const char* red) {
  pantallaFija("Conectando WiFi", red);  // la espera bloquea: se escribe antes
}

void conectarWifi() {
  wifiAlProbar = wifiLcdProbando;
  if (conectarWifiRedes()) {
    lcd::mensaje("B>", "WiFi OK, conectando broker");
  } else {
    pantallaFija("WiFi FALLO", "reintentando");
    delay(1500);
  }
}

void reconnectMqtt() {
  static unsigned long tIntento = 0;
  if (millis() - tIntento < 3000) return;
  tIntento = millis();
  String id = "ESP32-Brazo-" + String((uint32_t)random(0xffff), HEX);
  LOG("[MQTT] Conectando como %s ... ", id.c_str());
  if (client.connect(id.c_str(), mqtt_user, mqtt_pass)) {
    LOG("OK\n");
    client.subscribe(T_CMD, 1);
    client.subscribe(T_CONFIG, 1);
    client.subscribe(T_CARRO_TELEM);   // pantalla: estado del carro
    client.subscribe(T_CARRO_EVENTO);  // pantalla: mensajes del carro
    evento("brazo conectado (%d parametros, encoder %s)", P_COUNT, encEstado());
    pubConfigPendiente = true;
  } else {
    LOG("FALLO rc=%d\n", client.state());
  }
}

// ============================================================
void setup() {
  pinMode(PIN_EN, OUTPUT);     // OJO: en el core ESP32 3.x digitalWrite ANTES de pinMode se ignora
  digitalWrite(PIN_EN, HIGH);  // driver apagado desde el arranque (el pull-up de 10k a 3,3 V cubre el boot)
  pinMode(PIN_STEP, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_DIR, LOW);
  for (int i = 0; i < 3; i++) {
    pinMode(J[i].pin, OUTPUT);
    digitalWrite(J[i].pin, LOW);
  }

  Serial.begin(115200);
  delay(300);
  LOG("\n=== RASTROJERO - BRAZO (%d parametros) ===\n", P_COUNT);

  for (int i = 0; i < 3; i++) {
    pwmInit(J[i].pin, J[i].canal, SERVO_FREQ, SERVO_RES);
    servoSoltar(i);
  }

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);  // 27/11: 100 kHz por la LCD (PCF8574); el AS5600 anda igual

  if (lcd::iniciar()) {
    LOG("[LCD] OK en 0x%02X (%dx%d)\n", lcd::addr, LCD_COLS, LCD_ROWS);
    pantallaFija("   RASTROBOT", "Robotito FIUNLZ");
    delay(2000);
  } else {
    LOG("[LCD] no encontrada (sigue sin pantalla)\n");
  }

  mtxSt = xSemaphoreCreateMutex();
  stAplicarParams();
  float d = encPromedio(8);
  if (!isnan(d)) {
    stFijarPos(gradosAPasos(d));
    LOG("[ENC] OK raw=%u  base=%.1f grados  AGC=%u (%s)\n", enc.raw, d, enc.agc, encEstado());
  } else {
    LOG("[ENC] %s - la base arranca en 0 sin referencia\n", encEstado());
  }
  xTaskCreatePinnedToCore(tareaStepper, "stepper", 4096, NULL, 1, NULL, 0);

  conectarWifi();

  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
  client.setBufferSize(2304);
  client.setKeepAlive(15);
}

void loop() {
  static bool estabaConectado = false;

  if (WiFi.status() != WL_CONNECTED) {
    pararTodo();
    estabaConectado = false;
    conectarWifi();
    return;
  }
  if (!client.connected()) {
    if (estabaConectado) {
      pararTodo();
      LOG("[MQTT] Conexion perdida -> base frenada, servos quietos\n");
      lcd::mensaje("B>", "broker PERDIDO: brazo frenado");
      estabaConectado = false;
    }
    reconnectMqtt();
  } else {
    estabaConectado = true;
    client.loop();
  }

  if (millis() - tUltEncoder >= PERIODO_ENCODER) {
    tUltEncoder = millis();
    encLeer();
  }
  actualizarBase();
  actualizarServos();
  actualizarSecuencia();
  actualizarCola();

  if (client.connected()) {
    if (pubConfigPendiente) {
      pubConfigPendiente = false;
      publicarConfig();
    }
    if (millis() - tUltTelemetria >= PERIODO_TELEMETRIA) {
      tUltTelemetria = millis();
      publicarTelemetria();
    }
  }

  if (millis() - tUltPantalla >= 100) {
    tUltPantalla = millis();
    pantallaActualizar();
  }
  lcd::servicio(6);  // como mucho ~3 ms por vuelta: no traba el loop
  delay(1);
}
