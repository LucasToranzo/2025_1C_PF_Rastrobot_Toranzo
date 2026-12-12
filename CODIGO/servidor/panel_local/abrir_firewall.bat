@echo off
REM Ejecutar UNA VEZ como administrador (clic derecho > Ejecutar como administrador).
REM Permite conexiones entrantes al broker (1883) y al panel (5000) en redes Privadas.
netsh advfirewall firewall add rule name="Rastrojero MQTT 1883" dir=in action=allow protocol=TCP localport=1883 profile=private
netsh advfirewall firewall add rule name="Rastrojero Panel 5000" dir=in action=allow protocol=TCP localport=5000 profile=private
echo.
echo Listo. La red WiFi del router tiene que estar marcada como "Privada" en Windows.
pause
