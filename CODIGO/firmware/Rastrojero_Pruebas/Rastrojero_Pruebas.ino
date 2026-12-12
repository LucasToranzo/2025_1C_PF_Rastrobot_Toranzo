/* ============================================================
   Rastrojero_Pruebas.ino  -  Firmware de PRUEBAS y CALIBRACION del chasis
   ------------------------------------------------------------
   Se maneja desde el panel web (panel_rastrojero.py). No hace falta
   mandar nada a mano por MQTT.

   PINOUT (igual a Control_Carro_ESP32.ino):
     L298N IZQ : IN1=27  IN2=26  IN3=25  IN4=32
     L298N DER : IN1=22  IN2=19  IN3=18  IN4=33
     HC-SR04   : TRIG=13  ECHO=4  (ECHO con divisor a 3.3V)
     Servo 9g  : 21  (sostiene el HC-SR04)
     IR (3)    : 34=izq (OUT2)  35=CENTRO (OUT3)  39=der (OUT4)   [36/OUT5 sin uso]

   CANALES (para el mapeo de ruedas, se ajusta desde el panel):
     1 = driver IZQ OUT1-OUT2 (IN1/IN2)    2 = driver IZQ OUT3-OUT4 (IN3/IN4)
     3 = driver DER OUT1-OUT2 (IN1/IN2)    4 = driver DER OUT3-OUT4 (IN3/IN4)

   PARAMETROS: todos los valores ajustables viven en config_rastrojero.h
   (incluidos los del esquive: grupo "Esquive" en el panel).
   Se cambian en vivo desde el panel (quedan en RAM). Para que queden
   fijos: en el panel "Exportar config_rastrojero.h", reemplazar el
   archivo en esta carpeta y volver a flashear.

   TOPICOS MQTT:
     robot/cmd             <- comandos  {"c":"mover","dir":"adelante","ms":0}
     robot/config          <- {"set":{...}}  /  {"get":1}
     robot/config/actual   -> {"p":{...}}   (todos los parametros)
     robot/telemetria      -> estado cada 250 ms
     robot/evento          -> texto
     robot/sensado         -> {"a":grados,"d":cm}
     robot/qr_solicitud    -> pedido de QR al llegar a una marca
     robot/qr_confirmacion <- {"resultado":"..."}

   24/11 - MISION (panel -> pestaña Vision):
     - "mover" acepta "vel" (10-100 %, default 100) para avanzar lento
       buscando la caja con la camara.
     - "linea" / "linea_obj" aceptan "ignorar_ms": durante ese tiempo no
       frena por marca (para salir de la marca donde se agarro la caja).
     - Esquive: el giro a la der del paso 3 tiene su propio tiempo
       (esq_t_giro_d) y la diagonal por defecto es 500 ms (antes 1500).
     - "linea_ms" {"ms":N}: avanza SIGUIENDO LA LINEA durante N ms (a la
       velocidad de linea, lin_escala) y frena; evento "pulso linea N ms
       terminado". No frena por marcas ni esquiva obstaculos. Si pierde la
       linea, la busca como siempre (retrocede y barre) y ese tiempo no
       cuenta. Lo usa la mision para acercarse a la caja sin salirse.

   09/11 - MOTORES 100 RPM 12V:
     - Seguimiento de linea CONTINUO (ya no por pulsos), PWM 255.
     - Linea perdida (000 sostenido > lin_t_perdida): gira en el lugar
       barriendo izq/der (T, 2T, 3T, 4T; izq primero con bus_prior=2) y
       corta apenas un IR marca.
     - Obstaculo (HC-SR04, en LINEA y LINEA_OBJ): gira 45 izq, HC a la
       derecha, avanza en diagonal, gira 45 der (paralelo), avanza lento
       mientras vea el objeto a la derecha, gira 45 der hacia la linea, la
       cruza y se alinea girando a la izq hasta que el centro la toma.

   SEGURIDAD:
     - Motores y servo en LOW desde el arranque; el servo recien se
       habilita despues de conectar el WiFi.
     - Sin MQTT o sin WiFi -> todo frenado.
     - Modo "mantener": si el panel deja de mandar refresco, frena solo
       (failsafe_ms).
     - Cualquier comando nuevo o STOP corta la secuencia en curso.
   ============================================================ */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "config_rastrojero.h"
#include "credenciales.h"
#include "wifi_redes.h"

#define DEBUG_SERIAL true
#if DEBUG_SERIAL
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...)
#endif

// ============================================================
// PINES
// ============================================================
#define IZQ_IN1 27
#define IZQ_IN2 26
#define IZQ_IN3 25
#define IZQ_IN4 32
#define DER_IN1 22
#define DER_IN2 19
#define DER_IN3 18
#define DER_IN4 33

#define TRIG 13
#define ECHO 4
#define SERVO_PIN 21

// 01/11: se usan solo 3 sensores. El CENTRO (OUT3) es el que sigue la linea.
#define IR_IZQ 34  // OUT2 - a la izquierda del centro
#define IR_CEN 35  // OUT3 - centro
#define IR_DER 39  // OUT4 - a la derecha del centro

// ============================================================
// PWM (LEDC)
// ============================================================
#define MOTOR_FREQ 1000
#define MOTOR_RES 8
#define CH_SERVO 8
#define SERVO_FREQ 50
#define SERVO_RES 16
#define SERVO_US_MIN 500
#define SERVO_US_MAX 2500

const int CANAL_PIN_A[4] = { IZQ_IN1, IZQ_IN3, DER_IN1, DER_IN3 };
const int CANAL_PIN_B[4] = { IZQ_IN2, IZQ_IN4, DER_IN2, DER_IN4 };
const int CANAL_LEDC_A[4] = { 0, 2, 4, 6 };
const int CANAL_LEDC_B[4] = { 1, 3, 5, 7 };

// ============================================================
// WiFi / MQTT
// ============================================================
// Claves en credenciales.h (no se sube a GitHub). Redes WiFi: ver wifi_redes.h
const char* mqtt_server = MQTT_HOST;
const int mqtt_port = MQTT_PORT;
const char* mqtt_user = MQTT_USER;
const char* mqtt_pass = MQTT_PASS;

const char* T_CMD = "robot/cmd";
const char* T_CONFIG = "robot/config";
const char* T_CONFIG_ACTUAL = "robot/config/actual";
const char* T_TELEMETRIA = "robot/telemetria";
const char* T_EVENTO = "robot/evento";
const char* T_SENSADO = "robot/sensado";
const char* T_QR_PEDIR = "robot/qr_solicitud";
const char* T_QR_RESP = "robot/qr_confirmacion";

const unsigned long TIMEOUT_WIFI = 15000;
const unsigned long PERIODO_TELEMETRIA = 250;

WiFiClientSecure espClient;
PubSubClient client(espClient);

// ============================================================
// PARAMETROS (generados desde config_rastrojero.h)
// ============================================================
enum ParamId {
#define X(n, v) PI_##n,
  PARAMS(X)
#undef X
    P_COUNT
};
int P[P_COUNT] = {
#define X(n, v) v,
  PARAMS(X)
#undef X
};
const char* const P_NOMBRE[P_COUNT] = {
#define X(n, v) #n,
  PARAMS(X)
#undef X
};
#define PR(n) (P[PI_##n])

// Ruedas fisicas
enum { W_DI = 0, W_TI = 1, W_DD = 2, W_TD = 3 };
const char* const W_NOMBRE[4] = { "DI", "TI", "DD", "TD" };
const int PID_CH[4] = { PI_ch_DI, PI_ch_TI, PI_ch_DD, PI_ch_TD };
const int PID_INV[4] = { PI_inv_DI, PI_inv_TI, PI_inv_DD, PI_inv_TD };
const int PID_AV[4] = { PI_av_DI, PI_av_TI, PI_av_DD, PI_av_TD };
const int PID_GI[4] = { PI_gi_DI, PI_gi_TI, PI_gi_DD, PI_gi_TD };
const int PID_LA[4] = { PI_la_DI, PI_la_TI, PI_la_DD, PI_la_TD };

// Direcciones (signo por rueda DI, TI, DD, TD) - mecanum en "X"
enum Dir { D_NINGUNA, D_ADELANTE, D_ATRAS, D_GIRO_IZQ, D_GIRO_DER, D_LAT_IZQ, D_LAT_DER };
const int8_t SIGNO_DIR[7][4] = {
  { 0, 0, 0, 0 },      // ninguna
  { 1, 1, 1, 1 },      // adelante
  { -1, -1, -1, -1 },  // atras
  { -1, -1, 1, 1 },    // giro izq (antihorario)
  { 1, 1, -1, -1 },    // giro der
  { -1, 1, 1, -1 },    // lateral izq
  { 1, -1, -1, 1 },    // lateral der
};
const char* const DIR_NOMBRE[7] = { "-", "adelante", "atras", "giro_izq", "giro_der", "lat_izq", "lat_der" };

// ============================================================
// ESTADO
// ============================================================
enum Modo { M_REPOSO, M_MANUAL, M_RUEDA, M_LINEA, M_LINEA_OBJ, M_SENSADO };
const char* const MODO_NOMBRE[] = { "REPOSO", "MANUAL", "RUEDA", "LINEA", "LINEA_OBJ", "SENSADO" };
enum Sub { S_SIGUIENDO, S_MARCA, S_OBST_ESPERA, S_ESQUIVE };
const char* const SUB_NOMBRE[] = { "SIGUIENDO", "EN_MARCA", "OBSTACULO", "ESQUIVANDO" };

Modo modo = M_REPOSO;
Sub sub = S_SIGUIENDO;
uint32_t ep = 0;  // "epoca": cambia con cada comando nuevo y aborta secuencias

// manual
Dir manualDir = D_NINGUNA;
uint32_t manualMs = 0;
int manualPct = 100;  // velocidad del modo manual (% del PWM calibrado)
bool manualNuevo = false;
unsigned long manualHasta = 0;
unsigned long tUltMover = 0;

// prueba de rueda / canal
int ruedaIdx = 0;       // 0..3 rueda fisica, o 1..4 canal si ruedaCanal
bool ruedaCanal = false;
int ruedaPwm = 0;
uint32_t ruedaMs = 1500;
bool ruedaKick = true;
bool ruedaNuevo = false;
unsigned long ruedaHasta = 0;

// linea
int ultimoLado = -1;  // -1 izq, +1 der
bool busqActiva = false;
int busqDir = -1, busqPaso = 0;
bool busqAtras = false;                  // pendiente: retroceder un toque antes de barrer
const int BUSQ_PASOS = 4;                // giros por barrido (T, 2T, 3T, 4T alternando lados)
const uint32_t BUSQ_T_MAX = 2500;        // tope de un giro de busqueda [ms]
unsigned long tBusqInicio = 0;
unsigned long tIgnorarMarcaHasta = 0;
unsigned long tLibre = 0;
const char* decision = "-";

// movimiento continuo / obstaculos (09/11)
Dir dirActual = D_NINGUNA;               // direccion aplicada ahora (conducir() solo cambia si difiere)
unsigned long tCero = 0;                 // desde cuando los 3 IR leen blanco
bool lineaInicio = false;                // centrar el servo al arrancar el modo linea
bool lineaPulso = false;                 // "linea_ms": seguir la linea un tiempo y frenar
uint32_t lineaPulsoMs = 0;               // tiempo pedido
uint32_t lineaAcum = 0;                  // tiempo siguiendo (sin contar la busqueda de la linea)
unsigned long lineaPrev = 0, lineaIni = 0;
int obsConf = 0;                         // lecturas seguidas con obstaculo
unsigned long tEsperaObs = 0;
const uint32_t PAUSA_INVERSION = 40;     // freno antes de invertir el giro de una rueda [ms]
unsigned long t111 = 0;                  // desde cuando los 3 IR leen negro

// marca
int marcaFase = 0;
unsigned long tMarca = 0;
bool qrRecibido = false;
char qrResultado[48] = "";
bool continuarPedido = false;

// sensado
enum { SEN_FIJO, SEN_BARRIDO, SEN_UNO };
int sensTipo = SEN_BARRIDO;
int sensAng = 20;
bool sensNuevo = false;
int svDir = 1;
int svPasadas = 0;
unsigned long tUltSensado = 0;

// servo
bool servoListo = false;
int servoAng = -1;
int servoPedido = -1;

// sensores
long distancia = 999;
uint8_t irBits = 0;
unsigned long tUltUltra = 0;

// ruedas
int pwActual[4] = { 0, 0, 0, 0 };  // PWM con signo por rueda fisica (antes de invertir)
int ultV[4] = { 0, 0, 0, 0 };

bool pubConfigPendiente = false;
unsigned long tUltTelemetria = 0;

#if ARDUINOJSON_VERSION_MAJOR >= 7
JsonDocument docIn;
#else
StaticJsonDocument<3072> docIn;
#endif

// ============================================================
// PROTOTIPOS
// ============================================================
void fondo();
bool esperar(uint32_t ms, uint32_t miEp);
void evento(const char* fmt, ...);
void detenerDuro();
void cambiarModo(Modo m);
void publicarPunto(int a, long d);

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

// ============================================================
// MOTORES
// ============================================================
// n = 1..4, v = -255..255  (sin mapeo ni inversion)
void canalPWM(int n, int v) {
  if (n < 1 || n > 4) return;
  int i = n - 1;
  v = constrain(v, -255, 255);
  if (v >= 0) {
    pwmWrite(CANAL_PIN_A[i], CANAL_LEDC_A[i], v);
    pwmWrite(CANAL_PIN_B[i], CANAL_LEDC_B[i], 0);
  } else {
    pwmWrite(CANAL_PIN_A[i], CANAL_LEDC_A[i], 0);
    pwmWrite(CANAL_PIN_B[i], CANAL_LEDC_B[i], -v);
  }
}

// rueda fisica (aplica mapeo de canal e inversion)
void ruedaRaw(int w, int v) {
  v = constrain(v, -255, 255);
  pwActual[w] = v;
  if (P[PID_INV[w]]) v = -v;
  canalPWM(P[PID_CH[w]], v);
}

void detenerDuro() {
  dirActual = D_NINGUNA;
  for (int n = 1; n <= 4; n++) canalPWM(n, 0);
  for (int w = 0; w < 4; w++) {
    pwActual[w] = 0;
    ultV[w] = 0;
  }
}

// Aplica un vector de PWM con impulso escalonado si arranca de cero
// o si alguna rueda invierte el sentido. Devuelve false si se aborto.
// kDuty < 0 -> usa kick_duty. kMs = 0 -> sin impulso (arranca directo con el PWM pedido).
bool aplicar(const int v[4], uint32_t miEp, int kMs, int kPaso, int kDuty = -1) {
  bool todoCero = true, desdeCero = true, inversion = false;
  for (int w = 0; w < 4; w++) {
    if (v[w] != 0) todoCero = false;
    if (ultV[w] != 0) desdeCero = false;
    if (ultV[w] != 0 && v[w] != 0 && ((ultV[w] > 0) != (v[w] > 0))) inversion = true;
  }
  if (todoCero) {
    detenerDuro();
    return true;
  }
  if (kMs > 0 && (desdeCero || inversion)) {
    if (inversion) {
      detenerDuro();
      if (!esperar(60, miEp)) return false;
    }
    const int orden[4] = { W_DI, W_DD, W_TI, W_TD };  // alterna lados
    for (int k = 0; k < 4; k++) {
      int w = orden[k];
      if (v[w] == 0) continue;
      int kd = max((kDuty >= 0) ? kDuty : PR(kick_duty), abs(v[w]));
      ruedaRaw(w, v[w] > 0 ? kd : -kd);
      if (k < 3 && kPaso > 0 && !esperar(kPaso, miEp)) return false;
    }
    if (!esperar(kMs, miEp)) return false;
  }
  for (int w = 0; w < 4; w++) {
    ruedaRaw(w, v[w]);
    ultV[w] = v[w];
  }
  return true;
}

void vectorDir(Dir d, int escalaPct, int v[4]) {
  const int* pid = PID_AV;
  int signo = 1;
  if (d == D_GIRO_IZQ || d == D_GIRO_DER) pid = PID_GI;
  if (d == D_LAT_IZQ || d == D_LAT_DER) {
    pid = PID_LA;
    if (PR(lat_inv)) signo = -1;
  }
  for (int w = 0; w < 4; w++) {
    long val = (long)SIGNO_DIR[d][w] * signo * P[pid[w]] * escalaPct / 100;
    v[w] = constrain((int)val, -255, 255);
  }
}

// Mueve en una direccion. ms>0: pulso de ms y frena. Devuelve false si se aborto.
bool mover(Dir d, uint32_t ms, int escalaPct, int kMs, int kPaso, uint32_t miEp, int kDuty = -1) {
  int v[4];
  vectorDir(d, escalaPct, v);
  if (!aplicar(v, miEp, kMs, kPaso, kDuty)) return false;
  if (ms > 0) {
    if (!esperar(ms, miEp)) return false;
    detenerDuro();
  }
  return true;
}

Dir parseDir(const char* s) {
  for (int i = 1; i < 7; i++)
    if (strcmp(s, DIR_NOMBRE[i]) == 0) return (Dir)i;
  return D_NINGUNA;
}

// ============================================================
// SERVO
// ============================================================
void servoInit() {
  pwmInit(SERVO_PIN, CH_SERVO, SERVO_FREQ, SERVO_RES);
  pwmWrite(SERVO_PIN, CH_SERVO, 0);
  servoListo = true;
}

void servoEscribir(int g) {
  if (!servoListo) return;
  g = constrain(g, 0, 180);
  long us = map(g, 0, 180, SERVO_US_MIN, SERVO_US_MAX);
  pwmWrite(SERVO_PIN, CH_SERVO, (uint32_t)(((uint64_t)us * 65535UL) / 20000UL));
  servoAng = g;
}

void servoApagar() {
  if (servoListo) pwmWrite(SERVO_PIN, CH_SERVO, 0);
}

bool servoIrYSoltar(int g, uint32_t miEp) {
  servoEscribir(g);
  bool ok = esperar(PR(sv_t_mover), miEp);
  servoApagar();
  return ok;
}

// ============================================================
// SENSORES
// ============================================================
long medirUna() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long dur = pulseIn(ECHO, HIGH, 25000);
  return (dur == 0) ? 999 : (long)(dur * 0.0343 / 2);
}

long medirDistancia() {
  long m = 999;
  int n = constrain(PR(us_muestras), 1, 5);
  for (int i = 0; i < n; i++) {
    if (i > 0) delay(8);
    long d = medirUna();
    if (d < m) m = d;
  }
  distancia = m;
  tUltUltra = millis();
  return m;
}

// 3 sensores: bit2 = izq, bit1 = centro, bit0 = der
uint8_t leerIR() {
  int negro = PR(ir_negro) ? HIGH : LOW;
  uint8_t v = 0;
  if (digitalRead(IR_IZQ) == negro) v |= 0b100;
  if (digitalRead(IR_CEN) == negro) v |= 0b010;
  if (digitalRead(IR_DER) == negro) v |= 0b001;
  if (PR(ir_espejo)) {
    v = ((v & 0b100) >> 2) | (v & 0b010) | ((v & 0b001) << 2);
  }
  irBits = v;
  return v;
}

// ============================================================
// MQTT: eventos, telemetria, config
// ============================================================
void evento(const char* fmt, ...) {
  char buf[160];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  LOG("[EV] %s\n", buf);
  if (client.connected()) client.publish(T_EVENTO, buf);
}

void publicarTelemetria() {
  char ir[4];  // "IZQ CEN DER", ej. "010" = centrado
  for (int i = 0; i < 3; i++) ir[i] = (irBits & (0b100 >> i)) ? '1' : '0';
  ir[3] = 0;
  char buf[320];
  bool conSub = (modo == M_LINEA || modo == M_LINEA_OBJ);
  snprintf(buf, sizeof(buf),
           "{\"m\":\"%s\",\"s\":\"%s\",\"ir\":\"%s\",\"d\":%ld,\"sv\":%d,"
           "\"pw\":[%d,%d,%d,%d],\"dec\":\"%s\",\"dir\":\"%s\",\"rssi\":%d,\"up\":%lu,\"heap\":%u}",
           MODO_NOMBRE[modo], conSub ? SUB_NOMBRE[sub] : "-", ir, distancia, servoAng,
           pwActual[0], pwActual[1], pwActual[2], pwActual[3], decision,
           (modo == M_MANUAL) ? DIR_NOMBRE[manualDir] : "-",
           WiFi.RSSI(), millis() / 1000, (unsigned)ESP.getFreeHeap());
  client.publish(T_TELEMETRIA, buf);
}

void publicarConfig() {
  String s;
  s.reserve(1600);
  s = "{\"p\":{";
  for (int i = 0; i < P_COUNT; i++) {
    if (i) s += ',';
    s += '"';
    s += P_NOMBRE[i];
    s += "\":";
    s += P[i];
  }
  s += "}}";
  bool ok = client.publish(T_CONFIG_ACTUAL, s.c_str());
  if (!ok) LOG("[MQTT] config demasiado grande para el buffer (%d bytes)\n", s.length());
}

int buscarParam(const char* nombre) {
  for (int i = 0; i < P_COUNT; i++)
    if (strcmp(nombre, P_NOMBRE[i]) == 0) return i;
  return -1;
}

// Tareas de fondo: se llaman en el loop y dentro de cualquier espera
void fondo() {
  if (!client.connected()) {
    if (modo != M_REPOSO || pwActual[0] || pwActual[1] || pwActual[2] || pwActual[3]) {
      ep++;
      detenerDuro();
      servoApagar();
      modo = M_REPOSO;
      LOG("[MQTT] Conexion perdida -> todo frenado\n");
    }
    return;
  }
  client.loop();
  if (pubConfigPendiente) {
    pubConfigPendiente = false;
    publicarConfig();
  }
  if (millis() - tUltTelemetria >= PERIODO_TELEMETRIA) {
    tUltTelemetria = millis();
    leerIR();
    publicarTelemetria();
  }
}

bool esperar(uint32_t ms, uint32_t miEp) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    fondo();
    if (ep != miEp) return false;
    delay(2);
  }
  return ep == miEp;
}

void cambiarModo(Modo m) {
  ep++;
  detenerDuro();
  modo = m;
  sub = S_SIGUIENDO;
  busqActiva = false;
  busqAtras = false;
  tCero = 0;
  t111 = 0;
  obsConf = 0;
  lineaPulso = false;
  decision = "-";
}

// ============================================================
// CALLBACK  (NO mueve motores salvo frenar; solo deja pedidos)
// ============================================================
void callback(char* topic, byte* payload, unsigned int length) {
  static char msg[2600];
  unsigned int n = min(length, (unsigned int)(sizeof(msg) - 1));
  memcpy(msg, payload, n);
  msg[n] = 0;
  LOG("<<< %s  %s\n", topic, msg);

  DeserializationError err = deserializeJson(docIn, (const char*)msg, n);  // copia: no toca msg

  if (strcmp(topic, T_QR_RESP) == 0) {
    const char* r = err ? msg : (const char*)(docIn["resultado"] | msg);
    strncpy(qrResultado, r, sizeof(qrResultado) - 1);
    qrResultado[sizeof(qrResultado) - 1] = 0;
    qrRecibido = true;
    return;
  }
  if (err) {
    evento("JSON invalido en %s", topic);
    return;
  }

  if (strcmp(topic, T_CONFIG) == 0) {
    if (docIn["set"].is<JsonObject>()) {
      JsonObject o = docIn["set"].as<JsonObject>();
      int ok = 0, mal = 0;
      for (JsonPair kv : o) {
        int i = buscarParam(kv.key().c_str());
        if (i >= 0) {
          P[i] = kv.value().as<int>();
          ok++;
        } else {
          mal++;
          evento("param desconocido: %s", kv.key().c_str());
        }
      }
      evento("config: %d parametros actualizados%s", ok, mal ? " (hay desconocidos)" : "");
    }
    pubConfigPendiente = true;  // responde siempre con la config completa
    return;
  }

  if (strcmp(topic, T_CMD) != 0) return;
  const char* c = docIn["c"] | "";

  if (strcmp(c, "stop") == 0) {
    cambiarModo(M_REPOSO);
    servoApagar();
    evento("STOP");
    return;
  }

  if (strcmp(c, "mover") == 0) {
    Dir d = parseDir(docIn["dir"] | "");
    if (d == D_NINGUNA) {
      evento("direccion invalida");
      return;
    }
    uint32_t ms = docIn["ms"] | 0;
    int pct = constrain((int)(docIn["vel"] | 100), 10, 100);
    tUltMover = millis();
    if (modo == M_MANUAL && d == manualDir && ms == 0 && manualMs == 0 && pct == manualPct) return;  // refresco
    cambiarModo(M_MANUAL);
    manualDir = d;
    manualMs = ms;
    manualPct = pct;
    manualHasta = 0;
    manualNuevo = true;
    return;
  }

  if (strcmp(c, "rueda") == 0 || strcmp(c, "canal") == 0) {
    bool esCanal = (strcmp(c, "canal") == 0);
    int idx = -1;
    if (esCanal) {
      idx = docIn["n"] | 0;
      if (idx < 1 || idx > 4) idx = -1;
    } else {
      const char* w = docIn["w"] | "";
      for (int i = 0; i < 4; i++)
        if (strcmp(w, W_NOMBRE[i]) == 0) idx = i;
    }
    if (idx < 0) {
      evento("rueda/canal invalido");
      return;
    }
    cambiarModo(M_RUEDA);
    ruedaCanal = esCanal;
    ruedaIdx = idx;
    ruedaPwm = constrain((int)(docIn["pwm"] | 150), -255, 255);
    ruedaMs = constrain((int)(docIn["ms"] | 1500), 100, 10000);
    ruedaKick = docIn["kick"].isNull() ? true : docIn["kick"].as<bool>();
    ruedaNuevo = true;
    return;
  }

  if (strcmp(c, "linea") == 0 || strcmp(c, "linea_obj") == 0) {
    bool obj = (strcmp(c, "linea_obj") == 0);
    cambiarModo(obj ? M_LINEA_OBJ : M_LINEA);
    uint32_t ign = docIn["ignorar_ms"] | 0;
    tIgnorarMarcaHasta = ign ? millis() + ign : 0;
    lineaInicio = true;
    evento(obj ? "INICIO seguimiento de linea + objetos" : "INICIO seguimiento de linea simple");
    return;
  }

  if (strcmp(c, "linea_ms") == 0) {
    uint32_t ms = docIn["ms"] | 0;
    if (ms == 0 || ms > 5000) {
      evento("linea_ms: ms fuera de rango (1-5000)");
      return;
    }
    cambiarModo(M_LINEA);
    lineaPulso = true;
    lineaPulsoMs = ms;
    lineaAcum = 0;
    lineaIni = lineaPrev = millis();
    tIgnorarMarcaHasta = 0xFFFFFFFFUL;  // durante el pulso no frena por marcas
    lineaInicio = false;                // no centra el servo del HC-SR04 (no se usa)
    return;
  }

  if (strcmp(c, "sensado") == 0) {
    const char* t = docIn["tipo"] | "barrido";
    cambiarModo(M_SENSADO);
    sensTipo = (strcmp(t, "fijo") == 0) ? SEN_FIJO : (strcmp(t, "uno") == 0) ? SEN_UNO : SEN_BARRIDO;
    sensAng = constrain((int)(docIn["ang"] | PR(sv_centro)), 0, 180);
    sensNuevo = true;
    return;
  }

  if (strcmp(c, "servo") == 0) {
    cambiarModo(M_REPOSO);
    servoPedido = constrain((int)(docIn["ang"] | PR(sv_centro)), 0, 180);
    return;
  }

  if (strcmp(c, "continuar") == 0) {
    continuarPedido = true;
    return;
  }
  if (strcmp(c, "ping") == 0) {
    evento("pong (modo %s)", MODO_NOMBRE[modo]);
    return;
  }
  evento("comando desconocido: %s", c);
}

// ============================================================
// TAREAS
// ============================================================
void tareaManual() {
  uint32_t e = ep;
  if (manualNuevo) {
    manualNuevo = false;
    int v[4];
    vectorDir(manualDir, manualPct, v);
    if (!aplicar(v, e, PR(kick_ms), PR(kick_paso))) return;
    if (manualMs > 0) manualHasta = millis() + manualMs;
    tUltMover = millis();
  }
  if (manualMs > 0) {
    if (manualHasta && (long)(millis() - manualHasta) >= 0) {
      cambiarModo(M_REPOSO);
      evento("pulso %s %lu ms terminado", DIR_NOMBRE[manualDir], (unsigned long)manualMs);
    }
  } else if (millis() - tUltMover > (unsigned long)PR(failsafe_ms)) {
    cambiarModo(M_REPOSO);
    evento("failsafe: sin refresco del panel, frenado");
  }
}

void tareaRueda() {
  uint32_t e = ep;
  if (ruedaNuevo) {
    ruedaNuevo = false;
    int s = (ruedaPwm >= 0) ? 1 : -1;
    int kd = max(PR(kick_duty), abs(ruedaPwm)) * s;
    if (ruedaCanal) {
      evento("TEST canal %d  pwm %d  %lu ms (sin mapeo ni inversion)", ruedaIdx, ruedaPwm, (unsigned long)ruedaMs);
      if (ruedaKick && PR(kick_ms) > 0) {
        canalPWM(ruedaIdx, kd);
        if (!esperar(PR(kick_ms), e)) return;
      }
      canalPWM(ruedaIdx, ruedaPwm);
    } else {
      evento("TEST rueda %s (canal %d%s)  pwm %d  %lu ms", W_NOMBRE[ruedaIdx], P[PID_CH[ruedaIdx]],
             P[PID_INV[ruedaIdx]] ? ", invertida" : "", ruedaPwm, (unsigned long)ruedaMs);
      if (ruedaKick && PR(kick_ms) > 0) {
        ruedaRaw(ruedaIdx, kd);
        if (!esperar(PR(kick_ms), e)) return;
      }
      ruedaRaw(ruedaIdx, ruedaPwm);
    }
    ruedaHasta = millis() + ruedaMs;
  }
  if ((long)(millis() - ruedaHasta) >= 0) {
    cambiarModo(M_REPOSO);
    evento("TEST terminado");
  }
}

// ============================================================
// MOVIMIENTO CONTINUO (09/11)
// ============================================================
// Aplica una direccion y la DEJA andando. Solo toca los motores si la
// direccion cambia. Si alguna rueda invierte el sentido, frena
// PAUSA_INVERSION ms antes (evita el pico de corriente en el L298N).
bool conducir(Dir d, int esc, uint32_t e) {
  if (d == dirActual) return true;
  int v[4];
  vectorDir(d, esc, v);
  for (int w = 0; w < 4; w++) {
    if (ultV[w] != 0 && v[w] != 0 && ((ultV[w] > 0) != (v[w] > 0))) {
      detenerDuro();
      if (!esperar(PAUSA_INVERSION, e)) return false;
      break;
    }
  }
  if (!aplicar(v, e, 0, 0)) return false;
  dirActual = d;
  return true;
}

// Pulso de avance (se usa solo para salir de la marca).
bool pulsoAvance(uint32_t t, uint32_t e) {
  return mover(D_ADELANTE, t, PR(lin_escala), PR(lin_kick_ms), PR(lin_kick_paso), e, PR(lin_kick_duty));
}

// Se mueve en 'd' hasta 'ms' SENSANDO TODO EL TIEMPO: frena en el instante
// en que algun IR marca. 1 = encontro la linea, 0 = no, -1 = abortado.
int moverHastaLinea(Dir d, int esc, uint32_t ms, uint32_t e) {
  if (!conducir(d, esc, e)) return -1;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    fondo();
    if (ep != e) {
      detenerDuro();
      return -1;
    }
    if (leerIR() != 0) {
      detenerDuro();
      return 1;
    }
    delay(1);
  }
  detenerDuro();
  return 0;
}

int girarBuscando(int dir, uint32_t ms, uint32_t e) {
  return moverHastaLinea(dir < 0 ? D_GIRO_IZQ : D_GIRO_DER, PR(lin_giro_escala), ms, e);
}

// ============================================================
// ULTRASONIDO Y ESQUIVE (09/11)
// ============================================================
// Medicion rapida: 1 muestra, alcance ~1 m (bloquea como mucho ~6 ms),
// para no frenar la lectura de los IR mientras sigue la linea.
long medirRapida() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long dur = pulseIn(ECHO, HIGH, 6000);
  long d = (long)(dur * 0.0343 / 2);
  distancia = (dur == 0 || d < 2) ? 999 : d;  // sin eco o lectura espuria = libre
  tUltUltra = millis();
  return distancia;
}

// Apunta el servo a 'ang', espera y mide (varias muestras). -1 = abortado.
long mirar(int ang, uint32_t e) {
  if (!servoIrYSoltar(ang, e)) return -1;
  if (!esperar(60, e)) return -1;
  long d = medirDistancia();
  publicarPunto(ang, d);
  return d;
}

// Se mueve en 'd' hasta que se cumpla la condicion de los IR o pasen 'ms':
//   hasta = 0 -> hasta que TODOS lean blanco (000)
//   hasta = mascara -> hasta que algun bit de la mascara lea negro
// 1 = se cumplio, 0 = tiempo agotado, -1 = abortado.
int moverHastaIR(Dir d, int esc, uint32_t ms, uint8_t hasta, uint32_t e) {
  if (!conducir(d, esc, e)) return -1;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    fondo();
    if (ep != e) {
      detenerDuro();
      return -1;
    }
    uint8_t ir = leerIR();
    if ((hasta == 0) ? (ir == 0) : ((ir & hasta) != 0)) {
      detenerDuro();
      return 1;
    }
    delay(1);
  }
  detenerDuro();
  return 0;
}

void esperarObstaculo(const char* motivo) {
  detenerDuro();
  evento("%s: espera", motivo);
  sub = S_OBST_ESPERA;
  tLibre = 0;
  tEsperaObs = millis();
  tUltUltra = 0;
}

void esquiveFalla(const char* motivo) {
  servoIrYSoltar(PR(sv_centro), ep);
  evento("ESQUIVE fallido: %s -> frenado", motivo);
  cambiarModo(M_REPOSO);
}

// Esquive (09/11), siempre por la IZQUIERDA:
//  1) gira 45 izq en el lugar (esq_t_giro) y apunta el HC a la derecha (sv_der)
//  2) avanza en diagonal (esq_t_avance, ~20-30 cm): se corre de la linea
//  3) gira 45 der (esq_t_giro_d, aparte porque el giro a la der rinde menos): queda paralelo a la linea
//  4) avanza LENTO mientras el HC vea el objeto a la derecha; cuando deja de
//     verlo esq_t_libre ms, frena
//  5) gira 45 der (esq_t_vuelta) hacia la linea, avanza hasta verla, la cruza
//     y gira a la izq hasta que el CENTRO la toma -> sigue la linea
void esquivar(uint32_t e) {
  client.publish("robot/estado", "carro:obstaculo");
  detenerDuro();
  if (!esperar(PR(esq_pausa), e)) return;

  // 1) 45 izq + HC a la derecha
  evento("ESQ 1/5: giro 45 izq (%d ms), HC a la der", PR(esq_t_giro));
  decision = "ESQ-GIRO-I";
  if (!mover(D_GIRO_IZQ, PR(esq_t_giro), 100, 0, 0, e)) return;
  if (!servoIrYSoltar(PR(sv_der), e)) return;  // tambien hace de pausa

  // 2) diagonal
  evento("ESQ 2/5: diagonal (%d ms)", PR(esq_t_avance));
  decision = "ESQ-DIAG";
  if (!mover(D_ADELANTE, PR(esq_t_avance), 100, 0, 0, e)) return;
  if (!esperar(PR(esq_pausa), e)) return;

  // 3) 45 der: paralelo
  evento("ESQ 3/5: giro 45 der (%d ms), queda paralelo", PR(esq_t_giro_d));
  decision = "ESQ-GIRO-D";
  if (!mover(D_GIRO_DER, PR(esq_t_giro_d), 100, 0, 0, e)) return;
  if (!esperar(PR(esq_pausa), e)) return;

  // 4) avanza lento mientras vea el objeto a la derecha
  evento("ESQ 4/5: avanza lento mirando a la der");
  decision = "ESQ-PASA";
  servoEscribir(PR(sv_der));  // lo mantiene firme mientras avanza
  int umbral = PR(dist_obs) + PR(esq_margen);
  if (!conducir(D_ADELANTE, PR(esq_vel_lenta), e)) return;
  unsigned long t0 = millis(), tLib = 0;
  bool loVio = false;
  tUltUltra = 0;
  while (true) {
    if (!esperar(5, e)) return;
    unsigned long now = millis();
    if (now - t0 > (unsigned long)PR(esq_t_max_par)) { esquiveFalla("el objeto no termina"); return; }
    if (now - tUltUltra < (unsigned long)PR(us_periodo)) continue;
    long d = medirRapida();
    if (d <= umbral) {
      if (!loVio) evento("objeto a la der a %ld cm", d);
      loVio = true;
      tLib = 0;
    } else if (tLib == 0) {
      tLib = now;
    } else if (now - tLib > (unsigned long)PR(esq_t_libre) && now - t0 > (unsigned long)PR(esq_t_min_par)) {
      break;
    }
  }
  detenerDuro();
  evento("derecha libre%s", loVio ? "" : " (no llego a ver el objeto)");
  if (!servoIrYSoltar(PR(sv_centro), e)) return;

  // 5) 45 der hacia la linea y la busca
  evento("ESQ 5/5: giro 45 der (%d ms) y busca la linea", PR(esq_t_vuelta));
  decision = "ESQ-VUELVE";
  if (!mover(D_GIRO_DER, PR(esq_t_vuelta), 100, 0, 0, e)) return;
  if (!esperar(PR(esq_pausa), e)) return;
  int r = moverHastaIR(D_ADELANTE, PR(esq_vel_vuelta), PR(esq_t_buscar), 0b111, e);   // 11/12: despacio, para no pasarse de la linea
  if (r < 0) return;
  if (r == 1) {
    // termina de cruzarla y gira a la izq hasta que el centro la tome
    decision = "ESQ-ALINEA";
    if (moverHastaIR(D_ADELANTE, PR(esq_vel_vuelta), PR(esq_t_cruce), 0, e) < 0) return;
    if (!esperar(PR(esq_pausa), e)) return;
    if (moverHastaIR(D_GIRO_IZQ, PR(lin_giro_escala), PR(esq_t_giro) * 3, 0b010, e) < 0) return;
    evento("linea reencontrada tras esquivar");
  } else {
    evento("no aparecio la linea tras esquivar -> busqueda normal");
  }
  sub = S_SIGUIENDO;
  busqActiva = false;
  obsConf = 0;
  tCero = 0;
  tUltUltra = 0;
  // 11/12: al reencontrar la linea en diagonal los 3 IR pueden leer negro un instante: no es una marca
  tIgnorarMarcaHasta = millis() + (unsigned long)PR(esq_ignora_marca);
}

void tareaMarca(uint32_t e) {
  if (marcaFase == 0) {
    if (qrRecibido) {
      evento("QR recibido: %s", qrResultado);
      marcaFase = 1;
      tMarca = millis();
    } else if (PR(qr_timeout) > 0 && millis() - tMarca > (unsigned long)PR(qr_timeout)) {
      evento("QR: timeout sin respuesta");
      marcaFase = 1;
      tMarca = millis();
    }
  }
  bool salir = continuarPedido;
  if (marcaFase == 1 && PR(marca_espera) > 0 && millis() - tMarca > (unsigned long)PR(marca_espera)) salir = true;
  if (!salir) return;

  continuarPedido = false;
  evento("saliendo de la marca");
  decision = "SALE-MARCA";
  sub = S_SIGUIENDO;
  tIgnorarMarcaHasta = millis() + 1000;
  if (PR(marca_t_salida) > 0) pulsoAvance(PR(marca_t_salida), e);
}

void tareaLinea(bool obj) {
  uint32_t e = ep;

  if (lineaInicio) {  // HC-SR04 mirando al frente antes de arrancar
    lineaInicio = false;
    if (!servoIrYSoltar(PR(sv_centro), e)) return;
    tUltUltra = 0;
  }

  if (lineaPulso) {  // "linea_ms": cuenta solo el tiempo siguiendo la linea, no el de buscarla
    unsigned long ahora = millis();
    if (!busqActiva) lineaAcum += ahora - lineaPrev;
    lineaPrev = ahora;
    bool fin = lineaAcum >= lineaPulsoMs;
    if (!fin && ahora - lineaIni > lineaPulsoMs + (unsigned long)PR(lin_timeout)) {
      evento("linea_ms: no recupero la linea a tiempo");
      fin = true;
    }
    if (fin) {
      uint32_t ms = lineaPulsoMs;
      cambiarModo(M_REPOSO);
      tIgnorarMarcaHasta = 0;
      evento("pulso linea %lu ms terminado", (unsigned long)ms);
      return;
    }
  }

  if (obj && sub == S_MARCA) {
    tareaMarca(e);
    return;
  }

  // ---------- Obstaculo: esperando que se despeje ----------
  if (sub == S_OBST_ESPERA) {
    decision = "ESPERA-OBST";
    if (millis() - tUltUltra >= (unsigned long)PR(us_periodo)) medirRapida();
    if (distancia > PR(dist_obs) + 5) {
      if (tLibre == 0) tLibre = millis();
      else if (millis() - tLibre > (unsigned long)PR(obs_t_libre)) {
        evento("obstaculo despejado, reanuda");
        sub = S_SIGUIENDO;
        obsConf = 0;
        return;
      }
    } else {
      tLibre = 0;
    }
    esperar(30, e);
    return;
  }

  // ---------- Obstaculo al frente (solo yendo derecho) ----------
  bool deFrente = (dirActual == D_ADELANTE || dirActual == D_NINGUNA);  // no en giros (paredes en curvas)
  if (PR(obs_activo) && !lineaPulso && !busqActiva && deFrente && millis() - tUltUltra >= (unsigned long)PR(us_periodo)) {
    long d = medirRapida();
    obsConf = (d < PR(dist_obs)) ? obsConf + 1 : 0;
    if (obsConf >= PR(obs_confirma)) {
      obsConf = 0;
      detenerDuro();
      evento("OBSTACULO a %ld cm", d);
      if (PR(obs_accion) == 0) {
        esperarObstaculo("obstaculo");
      } else {
        sub = S_ESQUIVE;
        esquivar(e);
      }
      return;
    }
  }

  uint8_t ir = leerIR();

  // ---------- Marca: los 3 sensores en NEGRO ----------
  // (logica 111 = pines en 0 = LEDs apagados). Frena en los dos modos si dura
  // marca_t_conf. LINEA simple: fin de la prueba. LINEA_OBJ: pide QR.
  if (ir == 0b111) {
    if (t111 == 0) t111 = millis();
    if (PR(lin_marca) && millis() > tIgnorarMarcaHasta && millis() - t111 >= (unsigned long)PR(marca_t_conf)) {
      t111 = 0;
      detenerDuro();
      decision = "MARCA";
      if (!obj) {
        evento("MARCA (3 en negro): fin de la prueba de linea");
        cambiarModo(M_REPOSO);
        return;
      }
      sub = S_MARCA;
      marcaFase = 0;
      tMarca = millis();
      qrRecibido = false;
      continuarPedido = false;
      client.publish(T_QR_PEDIR, "{\"accion\":\"escanear_qr\"}");
      evento("MARCA: pidiendo QR");
      return;
    }
  } else t111 = 0;

  // ---------- Linea perdida: barrido girando en el lugar ----------
  // Un parpadeo corto del centro (000 menos de lin_t_perdida) se ignora:
  // sigue con el movimiento que venia haciendo.
  if (ir == 0) {
    if (!busqActiva) {
      if (tCero == 0) tCero = millis();
      if (millis() - tCero < (unsigned long)PR(lin_t_perdida)) {
        esperar(2, e);
        return;
      }
      detenerDuro();
      busqActiva = true;
      busqAtras = (PR(lin_t_atras) > 0);
      int prior = PR(bus_prior);
      busqDir = (prior == 1) ? 1 : (prior == 2) ? -1 : ultimoLado;
      busqPaso = 0;
      tBusqInicio = millis();
      evento("linea perdida: %sbusca primero a la %s", busqAtras ? "retrocede y " : "", busqDir < 0 ? "izq" : "der");
      if (!esperar(PR(lin_pausa), e)) return;
    }
    if (millis() - tBusqInicio > (unsigned long)PR(lin_timeout)) {
      evento("linea NO recuperada en %d ms -> fin", PR(lin_timeout));
      cambiarModo(M_REPOSO);
      return;
    }
    if (busqAtras) {
      busqAtras = false;
      decision = "ATRAS";
      if (!mover(D_ATRAS, PR(lin_t_atras), PR(lin_escala), 0, 0, e)) return;
      esperar(PR(lin_pausa), e);
      return;  // vuelve al loop: sensa antes de girar
    }
    // Barrido T izq, 2T der, 3T izq, 4T der (queda centrado cada 2 giros)
    uint32_t T = (uint32_t)max(PR(lin_t_busqueda), 10);
    uint32_t t = min(T * (uint32_t)(busqPaso + 1), BUSQ_T_MAX);
    decision = (busqDir < 0) ? "BUSCA-I" : "BUSCA-D";
    int r = girarBuscando(busqDir, t, e);
    if (r < 0) return;
    if (r == 1) {
      ultimoLado = busqDir;
      esperar(PR(lin_pausa), e);  // frena, y la proxima vuelta lee y sigue
      return;
    }
    if (!esperar(PR(lin_pausa), e)) return;
    busqDir = -busqDir;
    busqPaso++;
    if (busqPaso >= BUSQ_PASOS) {  // barrido completo sin encontrarla: recentra y repite
      uint32_t tc = min(T * (uint32_t)(BUSQ_PASOS / 2), BUSQ_T_MAX);
      int rc = girarBuscando(busqDir, tc, e);
      if (rc < 0) return;
      if (rc == 0) esperar(PR(lin_pausa), e);
      busqPaso = 0;
      busqAtras = (PR(lin_t_atras) > 0);
    }
    return;
  }

  tCero = 0;
  if (busqActiva) {
    busqActiva = false;
    evento("linea recuperada");
  }

  // ---------- Seguimiento CONTINUO ----------
  // 3 sensores (IZQ CEN DER), 1 = negro. Avanza con 010 (y 101). Si un lateral
  // ve la linea, gira HACIA ESE LADO en forma continua hasta que vuelva a
  // marcar solo el centro.
  // Si gira para el lado equivocado: activar "Espejar sensores" en el panel.
  int lado = 0;
  switch (ir) {
    case 0b100:
    case 0b110: lado = -1; decision = "GIRO-I"; break;  // linea a la izquierda
    case 0b001:
    case 0b011: lado = 1; decision = "GIRO-D"; break;   // linea a la derecha
    default: lado = 0; decision = "AVANZA"; break;
  }
  if (lado == 0) {
    conducir(D_ADELANTE, PR(lin_escala), e);
  } else {
    ultimoLado = lado;
    Dir d;
    if (PR(lin_corr) == 1) d = (lado < 0) ? D_LAT_IZQ : D_LAT_DER;
    else d = (lado < 0) ? D_GIRO_IZQ : D_GIRO_DER;
    conducir(d, PR(lin_giro_escala), e);
  }
  esperar(2, e);
}

void publicarPunto(int a, long d) {
  char buf[40];
  snprintf(buf, sizeof(buf), "{\"a\":%d,\"d\":%ld}", a, d);
  client.publish(T_SENSADO, buf);
}

void tareaSensado() {
  uint32_t e = ep;
  int lo = min(PR(sv_der), PR(sv_izq));
  int hi = max(PR(sv_der), PR(sv_izq));

  if (sensNuevo) {
    sensNuevo = false;
    svPasadas = 0;
    if (sensTipo == SEN_FIJO) {
      evento("SENSADO fijo a %d grados", sensAng);
      if (!servoIrYSoltar(sensAng, e)) return;
    } else {
      evento("SENSADO barrido %d..%d paso %d%s", lo, hi, PR(sv_paso), sensTipo == SEN_UNO ? " (una pasada)" : "");
      sensAng = lo;
      svDir = 1;
      servoEscribir(sensAng);
      if (!esperar(PR(sv_t_mover), e)) return;
    }
  }

  if (sensTipo == SEN_FIJO) {
    if (millis() - tUltSensado >= (unsigned long)PR(us_periodo)) {
      tUltSensado = millis();
      publicarPunto(sensAng, medirDistancia());
    }
    return;
  }

  // barrido
  servoEscribir(sensAng);
  if (!esperar(PR(sv_t_paso), e)) return;
  publicarPunto(sensAng, medirDistancia());

  int sig = sensAng + svDir * max(1, PR(sv_paso));
  if (sig > hi || sig < lo) {
    svDir = -svDir;
    svPasadas++;
    if (sensTipo == SEN_UNO) {
      servoIrYSoltar(PR(sv_centro), e);
      evento("barrido terminado");
      cambiarModo(M_REPOSO);
      return;
    }
    sig = constrain(sensAng + svDir * max(1, PR(sv_paso)), lo, hi);
  }
  sensAng = sig;
}

// ============================================================
// WIFI / MQTT
// ============================================================
void conectarWifi() {
  detenerDuro();
  conectarWifiRedes();  // prueba las redes de credenciales.h por prioridad
}

void reconnectMqtt() {
  static unsigned long tIntento = 0;
  if (millis() - tIntento < 3000) return;
  tIntento = millis();
  String id = "ESP32-Pruebas-" + String((uint32_t)random(0xffff), HEX);
  LOG("[MQTT] Conectando como %s ... ", id.c_str());
  if (client.connect(id.c_str(), mqtt_user, mqtt_pass)) {
    LOG("OK\n");
    client.subscribe(T_CMD, 1);
    client.subscribe(T_CONFIG, 1);
    client.subscribe(T_QR_RESP);
    evento("conectado (firmware de pruebas, %d parametros)", P_COUNT);
    pubConfigPendiente = true;
  } else {
    LOG("FALLO rc=%d\n", client.state());
  }
}

// ============================================================
void setup() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  Serial.begin(115200);
  delay(300);

  for (int i = 0; i < 4; i++) {
    pinMode(CANAL_PIN_A[i], OUTPUT);
    digitalWrite(CANAL_PIN_A[i], LOW);
    pinMode(CANAL_PIN_B[i], OUTPUT);
    digitalWrite(CANAL_PIN_B[i], LOW);
  }
  pinMode(IR_IZQ, INPUT);
  pinMode(IR_CEN, INPUT);
  pinMode(IR_DER, INPUT);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);

  for (int i = 0; i < 4; i++) {
    pwmInit(CANAL_PIN_A[i], CANAL_LEDC_A[i], MOTOR_FREQ, MOTOR_RES);
    pwmInit(CANAL_PIN_B[i], CANAL_LEDC_B[i], MOTOR_FREQ, MOTOR_RES);
  }
  detenerDuro();

  LOG("\n=== RASTROJERO - FIRMWARE DE PRUEBAS (%d parametros) ===\n", P_COUNT);

  conectarWifi();

  servoInit();
  servoIrYSoltar(PR(sv_centro), ep);

  espClient.setInsecure();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
  client.setBufferSize(2600);
  client.setKeepAlive(15);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    ep++;
    detenerDuro();
    servoApagar();
    modo = M_REPOSO;
    conectarWifi();
    return;
  }
  if (!client.connected()) reconnectMqtt();
  fondo();
  if (!client.connected()) return;

  if (servoPedido >= 0) {
    int g = servoPedido;
    servoPedido = -1;
    evento("servo a %d grados", g);
    servoIrYSoltar(g, ep);
  }

  switch (modo) {
    case M_MANUAL: tareaManual(); break;
    case M_RUEDA: tareaRueda(); break;
    case M_LINEA: tareaLinea(false); break;
    case M_LINEA_OBJ: tareaLinea(true); break;
    case M_SENSADO: tareaSensado(); break;
    default:
      if (millis() - tUltUltra >= (unsigned long)PR(us_periodo)) medirDistancia();
      break;
  }
}
