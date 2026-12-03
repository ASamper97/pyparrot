@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Primero ejecuta 0_instalar.bat
  pause
  exit /b 1
)
echo Enciende los Mambo que quieras buscar, cargados y sin conectar al movil.
echo Consejo: la primera vez hazlo con UN solo dron encendido para saber que direccion es cada uno.
echo.
".venv\Scripts\python.exe" -m pyparrot.scripts.findMinidrone --timeout 15
echo.
pause
