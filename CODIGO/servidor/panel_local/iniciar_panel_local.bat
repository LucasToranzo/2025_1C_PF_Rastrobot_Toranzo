@echo off
REM Abre el broker en otra ventana y corre el panel local en esta.
cd /d "%~dp0"
start "Broker MQTT Rastrojero" cmd /k call "%~dp0iniciar_broker.bat"
timeout /t 2 /nobreak >nul

REM Python: venv activo, o el venv del panel, o el python del sistema
set "PY=python"
if defined VIRTUAL_ENV goto correr
if exist "%~dp0..\Panel_Rastrojero\.venv\Scripts\python.exe" set "PY=%~dp0..\Panel_Rastrojero\.venv\Scripts\python.exe"
if exist "%~dp0..\Panel_Rastrojero\venv\Scripts\python.exe" set "PY=%~dp0..\Panel_Rastrojero\venv\Scripts\python.exe"
if exist "%USERPROFILE%\rastrojero\.venv\Scripts\python.exe" set "PY=%USERPROFILE%\rastrojero\.venv\Scripts\python.exe"
if exist "%USERPROFILE%\venvs\rastrojero\Scripts\python.exe" set "PY=%USERPROFILE%\venvs\rastrojero\Scripts\python.exe"
:correr
echo Usando: %PY%
"%PY%" panel_local.py %*
pause
