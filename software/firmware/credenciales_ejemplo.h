// credenciales_ejemplo.h
// Copiar como "credenciales.h" DENTRO de la carpeta de cada sketch (al lado
// del .ino) y completar. credenciales.h está en el .gitignore: nunca se sube.
#pragma once

struct RedWifi {
  const char* ssid;
  const char* pass;
};

// Redes en ORDEN DE PRIORIDAD (la primera que se vea y conecte, gana).
// Solo redes de 2.4 GHz con clave común (WPA2-Personal).
// El SSID tiene que ser EXACTO (mayúsculas, espacios, tildes).
static const RedWifi REDES_WIFI[] = {
  { "NOMBRE_HOTSPOT_IPHONE", "CLAVE_IPHONE" },   // 1. iPhone
  { "NOMBRE_WIFI_CASA",      "CLAVE_CASA" },     // 2. Casa
  { "NOMBRE_WIFI_FACULTAD",  "CLAVE_FACULTAD" }, // 3. Facultad
};

#define MQTT_HOST "TU_CLUSTER.s1.eu.hivemq.cloud"
#define MQTT_PORT 8883
#define MQTT_USER "TU_USUARIO_HIVEMQ"
#define MQTT_PASS "TU_CLAVE_HIVEMQ"
