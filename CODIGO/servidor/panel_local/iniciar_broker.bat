@echo off
REM Inicia Mosquitto con la configuracion de esta carpeta (puerto 1883, sin TLS).
set "MOSQ=C:\Program Files\mosquitto\mosquitto.exe"
if not exist "%MOSQ%" (
  echo No se encontro Mosquitto en "%MOSQ%".
  echo Instalarlo desde https://mosquitto.org/download/
  pause
  exit /b 1
)
netstat -ano | findstr /R /C:":1883 .*LISTENING" >nul
if not errorlevel 1 (
  echo El puerto 1883 ya esta en uso: probablemente el servicio de Windows "Mosquitto Broker".
  echo Detenerlo desde services.msc ^(o "net stop mosquitto" como administrador^) y volver a ejecutar.
  pause
  exit /b 1
)
echo Broker MQTT local en el puerto 1883. Cerrar esta ventana detiene el broker.
"%MOSQ%" -c "%~dp0mosquitto.conf" -v
pause
