@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Primero ejecuta 0_instalar.bat
  pause
  exit /b 1
)
echo PRUEBA SIN VOLAR: conecta, lee la bateria y desconecta. Los drones no despegan.
echo.
set DIRS=%*
if "%DIRS%"=="" set /p DIRS=Direcciones de los drones, separadas por espacios: 
if "%DIRS%"=="" (
  echo No has escrito ninguna direccion.
  pause
  exit /b 1
)
".venv\Scripts\python.exe" examples\demoMamboSwarm.py --dry-run %DIRS%
echo.
pause
