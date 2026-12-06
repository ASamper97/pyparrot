@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "LOG=%~dp0instalacion.log"
echo ==== Instalacion pyparrot %date% %time% ==== > "%LOG%"
set FALLO=

echo.
echo [1/5] Buscando Python 3.9 o superior...
set PY=
py -3 -c "import sys; sys.exit(0 if sys.version_info>=(3,9) else 1)" >nul 2>&1 && set "PY=py -3"
if not defined PY python -c "import sys; sys.exit(0 if sys.version_info>=(3,9) else 1)" >nul 2>&1 && set "PY=python"
if not defined PY (
  echo ERROR: no se encuentra Python 3.9 o superior.
  echo Instalalo desde https://www.python.org/downloads/ marcando "Add python.exe to PATH" y vuelve a ejecutar este archivo.
  echo RESULTADO: ERROR_PYTHON>> "%LOG%"
  goto fin
)
%PY% --version >> "%LOG%" 2>&1
%PY% --version

echo [2/5] Creando el entorno virtual .venv...
if not exist ".venv\Scripts\python.exe" %PY% -m venv .venv >> "%LOG%" 2>&1
if not exist ".venv\Scripts\python.exe" (
  echo ERROR creando el entorno virtual. Revisa instalacion.log
  echo RESULTADO: ERROR_VENV>> "%LOG%"
  goto fin
)
set "VPY=%~dp0.venv\Scripts\python.exe"

echo [3/5] Instalando dependencias, puede tardar uno o dos minutos...
"%VPY%" -m pip install --upgrade pip >> "%LOG%" 2>&1
"%VPY%" -m pip install -e . pytest >> "%LOG%" 2>&1
if errorlevel 1 (
  echo ERROR instalando dependencias. Revisa instalacion.log
  echo RESULTADO: ERROR_PIP>> "%LOG%"
  goto fin
)

echo [4/5] Ejecutando las pruebas con un Mambo simulado...
echo ---- pruebas ---->> "%LOG%"
"%VPY%" -m pytest tests -q -p no:warnings >> "%LOG%" 2>&1
if errorlevel 1 (
  echo ERROR: alguna prueba ha fallado. Revisa instalacion.log
  set FALLO=PRUEBAS
) else (
  echo Pruebas OK
)

echo [5/5] Comprobando el Bluetooth del portatil...
echo ---- bluetooth ---->> "%LOG%"
"%VPY%" -c "import asyncio; from bleak import BleakScanner; d = asyncio.run(BleakScanner.discover(timeout=5)); print('Bluetooth OK:', len(d), 'dispositivos BLE cerca')" >> "%LOG%" 2>&1
if errorlevel 1 (
  echo ERROR: no se puede usar el Bluetooth. Comprueba que esta activado en Windows.
  if defined FALLO (set FALLO=%FALLO%_BLUETOOTH) else (set FALLO=BLUETOOTH)
) else (
  echo Bluetooth OK
)

if defined FALLO (
  echo RESULTADO: ERROR_%FALLO%>> "%LOG%"
) else (
  echo RESULTADO: OK>> "%LOG%"
  echo.
  echo TODO LISTO. Siguiente paso: enciende un Mambo y ejecuta 1_buscar_drones.bat
)

:fin
echo.
echo ---- ultimas lineas de instalacion.log ----
powershell -NoProfile -Command "Get-Content -LiteralPath '%LOG%' -Tail 8"
echo.
pause
