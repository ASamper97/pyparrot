@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Primero ejecuta 0_instalar.bat
  pause
  exit /b 1
)
echo VUELO: despegan todos, se mantienen en el aire y aterrizan.
echo.
set DIRS=%*
if "%DIRS%"=="" set /p DIRS=Direcciones de los drones, separadas por espacios: 
if "%DIRS%"=="" (
  echo No has escrito ninguna direccion.
  pause
  exit /b 1
)
set HOVER=5
set /p HOVER=Segundos en el aire [5]: 
echo.
echo ANTES DE DESPEGAR, COMPRUEBA:
echo   - Interior con al menos 3x3 m despejados y nadie cerca
echo   - Suelo con dibujo y buena luz (el Mambo se orienta con la camara de abajo)
echo   - Unos 2 m entre drones y protectores de helices puestos
echo   - Ctrl+C hace aterrizar TODOS los drones
echo.
set OK=
set /p OK=Escribe SI para despegar: 
if /i not "%OK%"=="SI" (
  echo Cancelado, no despega ningun dron.
  pause
  exit /b 0
)
".venv\Scripts\python.exe" examples\demoMamboSwarm.py --hover %HOVER% %DIRS%
echo.
pause
