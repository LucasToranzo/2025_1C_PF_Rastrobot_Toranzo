# Panel local (broker MQTT en la PC, sin internet)

Versión del panel para una red WiFi propia (router sin salida a internet) con
Mosquitto corriendo en la misma PC que el panel. **No modifica** el panel original:
`panel_local.py` importa `panel_rastrojero.py` de la carpeta hermana
(`..\Panel_Rastrojero` o `..\panel_rastrojero`), le cambia el broker a
`127.0.0.1:1883` y le quita TLS. Usa los mismos parámetros, calibración de visión
y misión que el panel original.

## Instalación (una sola vez, con internet)
1. **Mosquitto**: instalador Windows x64 de https://mosquitto.org/download/ en la
   ruta por defecto (`C:\Program Files\mosquitto`). Destildar la opción *Service*
   del instalador. Si ya está instalado como servicio: `services.msc` →
   *Mosquitto Broker* → Detener y Tipo de inicio *Manual*.
2. **Python**: el mismo venv del panel original (flask, paho-mqtt>=2,
   opencv-python, numpy). No hace falta nada más.
3. **Firewall**: `abrir_firewall.bat` con clic derecho → *Ejecutar como administrador*.

## Uso
1. Conectar la PC a la WiFi del router y marcar esa red como **Privada** en Windows.
2. `iniciar_panel_local.bat`: abre el broker en otra ventana y el panel en esta.
   (Por separado: `iniciar_broker.bat` y `python panel_local.py`.)
3. La consola muestra la IP de la PC: es la que va en `MQTT_HOST` de los
   `credenciales.h` de los ESP32 (puerto 1883, cliente sin TLS).

## Archivos
| Archivo | Función |
|---|---|
| `panel_local.py` | Lanza el panel original contra el broker local |
| `mosquitto.conf` | Puerto 1883 en todas las interfaces, acceso anónimo |
| `iniciar_broker.bat` | Arranca Mosquitto con `mosquitto.conf` (log en vivo) |
| `iniciar_panel_local.bat` | Broker + panel |
| `abrir_firewall.bat` | Reglas de entrada 1883 y 5000 (perfil Privado) |

## Verificación
Ver todo el tráfico del robot:
`"C:\Program Files\mosquitto\mosquitto_sub.exe" -h 127.0.0.1 -t "robot/#" -v`

## Firmware para el broker local (`firmware_local/`)
Copias de los sketches con tres cambios respecto de `CODIGO/firmware/`:
`WiFiClient` en lugar de `WiFiClientSecure`, sin `setInsecure()`, y
`mqtt_local.h` (incluido después de `credenciales.h`) que fija
`MQTT_HOST` = IP de la PC y `MQTT_PORT` = 1883.

| Sketch | Carpeta |
|---|---|
| Chasis | `firmware_local/Rastrojero_Pruebas_Local/` |
| Brazo | `firmware_local/Control_Brazo_ESP32_Local/` |

Antes de compilar:
1. Copiar el `credenciales.h` de cada sketch original a su carpeta `_Local`
   (las redes WiFi y la clave se toman de ahí; está en el `.gitignore`).
2. Verificar en `mqtt_local.h` que la IP sea la que muestra `panel_local.py`.
3. Si se modificó el sketch original después de crear estas copias, repetir los
   tres cambios sobre la versión nueva en lugar de usar estas.
