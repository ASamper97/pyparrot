@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Primero ejecuta 0_instalar.bat
  pause
  exit /b 1
)
title Panel del enjambre (SIMULADO)
echo Abriendo el panel en el navegador... NO cierres esta ventana mientras uses el panel.
echo Al cerrarla, los drones en vuelo aterrizan y se desconectan.
echo.
".venv\Scripts\python.exe" -m pyparrot.panel --simulado
pause
