# Panel de pruebas Rastrojero

## Contenido
- `panel/panel_rastrojero.py` + `panel/templates/panel.html` → servidor web (Flask + MQTT)
- `firmware/Rastrojero_Pruebas/` → sketch del chasis (`.ino` + `config_rastrojero.h`)

## Puesta en marcha
1. `pip install flask paho-mqtt`
2. `python panel/panel_rastrojero.py` → abrir `http://localhost:5000` (o la IP que muestra la consola, desde el celular)
3. Flashear `Rastrojero_Pruebas.ino` (librerías: PubSubClient, ArduinoJson). Compila con core ESP32 2.x y 3.x.

## Orden recomendado (con las RUEDAS EN EL AIRE)
1. **Ruedas → canal crudo**: identificar qué rueda está en cada canal 1–4 y cargarlo en la tabla.
2. **Ruedas → ▲ por rueda**: tiene que ir hacia adelante; si no, *Invertir*.
3. **Tracción**: probar las 6 direcciones. Si "Lateral der" va a la izquierda → *Invertir sentido lateral*.
4. Recién ahí, en el piso: pulsos de 2000 ms para ajustar PWM por rueda.
5. **Línea simple** → **Sensado** → **Línea + objetos**.

## Guardar los ajustes
- Los cambios se aplican en vivo al robot (RAM).
- **Guardar** (Ctrl+S) los deja en `params_rastrojero.json` (con historial en `historial_params/`).
- Si el ESP se reinicia, el panel le reenvía todo al reconectar (se puede desactivar).
- Para el firmware: *Parámetros → ⬇ config_rastrojero.h*, reemplazar el archivo en la carpeta del sketch y flashear.

## Brazo
Firmware: `ESP 32/Control_Brazo_ESP32/` (`.ino` + `config_brazo.h`). Librerías: PubSubClient, ArduinoJson, **AccelStepper**.
Tópicos: `robot/brazo/cmd`, `robot/brazo/config`, `robot/brazo/config/actual`, `robot/brazo/telemetria`, `robot/brazo_estado` (eventos).

Orden de calibración (pestaña **Brazo**):
1. Vref del A4988 ya ajustada. **Habilitar NEMA** → **Jog +10°**: tiene que girar antihorario visto desde arriba (si no, *Invertir sentido del NEMA*).
2. **Prueba 90°** (con "Ignorar límites"): el resultado sale en Eventos. "Al revés" → *Invertir sentido del encoder*. Relación ≠ 1 → revisar MS1/MS2/MS3.
3. Llevar la base con jog a la dirección que va a ser 0° y **Fijar cero del encoder acá**. Ajustar *Base mínimo/máximo*.
4. **Energizar servos** (van a Home, de a uno). Calibrar *Hombro horizontal* y *Codo recto* con los botones; revisar inversiones.
5. Medir la geometría (grupo *Brazo · geometría*) y probar el modo cartesiano.
6. **Guardar** y exportar `config_brazo.h` a la carpeta del sketch.
