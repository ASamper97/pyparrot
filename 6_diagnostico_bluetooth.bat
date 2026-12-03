@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Primero ejecuta 0_instalar.bat
  pause
  exit /b 1
)
echo DIAGNOSTICO DE BLUETOOTH (el dron NO despega)
echo  - Cierra antes la ventana del panel si esta abierta
echo  - Deja UN Mambo encendido, cerca del portatil y sin conectar al movil
echo Tarda alrededor de un minuto. El resultado se guarda en diagnostico_bluetooth.log
echo.
".venv\Scripts\python.exe" -m pyparrot.scripts.diagnostico_ble %*
echo.
pause
