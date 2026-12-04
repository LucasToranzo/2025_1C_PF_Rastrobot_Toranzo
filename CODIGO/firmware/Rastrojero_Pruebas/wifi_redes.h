// wifi_redes.h - Conexión WiFi con varias redes por prioridad (ESP32)
// Va en la carpeta de cada sketch, junto a credenciales.h.
//
// conectarWifiRedes():
//   1) Escanea y marca cuáles de REDES_WIFI (credenciales.h) están a la vista.
//   2) Prueba SOLO las visibles, en orden de prioridad.
//   3) Si no se ve ninguna (o el escaneo falló), prueba todas en orden.
//   Devuelve true si conectó. redWifiActual = índice de la red (-1 = ninguna).
// wifiAlProbar: si el sketch le asigna una función, se llama antes de probar
//   cada red (lo usa el brazo para mostrarla en el LCD).
#pragma once
#include <WiFi.h>
#include "credenciales.h"

#ifndef WIFI_TIMEOUT_RED
#define WIFI_TIMEOUT_RED 10000  // ms de espera por cada red
#endif

const int N_REDES_WIFI = sizeof(REDES_WIFI) / sizeof(REDES_WIFI[0]);
int redWifiActual = -1;
void (*wifiAlProbar)(const char* ssid) = nullptr;

const char* ssidActual() {
  return (redWifiActual >= 0) ? REDES_WIFI[redWifiActual].ssid : "-";
}

static bool intentarRedWifi(int i) {
  Serial.printf("[WIFI] Probando %d/%d '%s' ", i + 1, N_REDES_WIFI, REDES_WIFI[i].ssid);
  if (wifiAlProbar) wifiAlProbar(REDES_WIFI[i].ssid);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(REDES_WIFI[i].ssid, REDES_WIFI[i].pass);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_RED) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    redWifiActual = i;
    Serial.printf(" OK  IP %s  %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    return true;
  }
  Serial.printf(" FALLO (status=%d: 1=no encuentra SSID, 4=clave)\n", WiFi.status());
  return false;
}

bool conectarWifiRedes() {
  redWifiActual = -1;
  WiFi.persistent(false);  // no gastar la flash guardando cada intento
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(100);

  // 1) Qué redes conocidas están a la vista
  bool visible[N_REDES_WIFI];
  int nVisibles = 0;
  for (int i = 0; i < N_REDES_WIFI; i++) visible[i] = false;
  int n = WiFi.scanNetworks();
  Serial.printf("[WIFI] Escaneo: %d redes\n", n);
  for (int k = 0; k < n; k++) {
    for (int i = 0; i < N_REDES_WIFI; i++) {
      if (!visible[i] && WiFi.SSID(k) == REDES_WIFI[i].ssid) {
        visible[i] = true;
        nVisibles++;
        Serial.printf("[WIFI]   visible: '%s'  %d dBm\n", REDES_WIFI[i].ssid, WiFi.RSSI(k));
      }
    }
  }
  WiFi.scanDelete();

  // 2) Visibles en orden de prioridad; 3) si no se vio ninguna, todas
  for (int i = 0; i < N_REDES_WIFI; i++) {
    if ((nVisibles == 0 || visible[i]) && intentarRedWifi(i)) return true;
  }
  Serial.println("[WIFI] No se pudo conectar a ninguna red");
  return false;
}
