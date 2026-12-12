// mqtt_local.h - Broker MQTT local (Mosquitto en la PC del panel, red WiFi propia)
// Se incluye DESPUÉS de credenciales.h y reemplaza el host y el puerto de HiveMQ.
// Usuario y clave de credenciales.h se siguen enviando: Mosquitto con
// allow_anonymous true los acepta sin validarlos.
#pragma once

#undef MQTT_HOST
#undef MQTT_PORT
#define MQTT_HOST "192.168.2.196"  // IP de la PC con Mosquitto (la muestra panel_local.py)
#define MQTT_PORT 1883              // MQTT sin TLS
