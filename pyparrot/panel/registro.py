"""
Registro automático de cada sesión del panel, en un CSV que abre Excel directamente.

Una fila por suceso: conexión (con lo que tardó), órdenes (despegar, aterrizar...),
cada cambio de estado de vuelo de cada dron, fallos y pérdidas de enlace.
Con esto se mide sin apuntar nada a mano cuánto tardan en conectar, si despegan
a la vez y cuántos drones aguanta el Bluetooth.
"""
import csv
import os
import threading
import time
from datetime import datetime

COLUMNAS = ["hora", "segundos", "dron", "direccion", "evento", "detalle", "bateria", "estado_vuelo"]


class Registro:
    def __init__(self, carpeta="registros"):
        self.carpeta = carpeta
        self.ruta = None
        self._f = None
        self._w = None
        self._lock = threading.Lock()
        self._t0 = time.monotonic()

    def _abrir(self):
        os.makedirs(self.carpeta, exist_ok=True)
        nombre = "sesion_%s.csv" % datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.ruta = os.path.join(self.carpeta, nombre)
        # utf-8 con BOM y ';' para que Excel en español lo abra bien con doble clic
        self._f = open(self.ruta, "w", newline="", encoding="utf-8-sig")
        self._w = csv.writer(self._f, delimiter=";")
        self._w.writerow(COLUMNAS)

    def evento(self, dron="", direccion="", evento="", detalle="", bateria=None, estado_vuelo=None):
        with self._lock:
            try:
                if self._f is None:
                    self._abrir()
                ahora = datetime.now()
                self._w.writerow([
                    ahora.strftime("%H:%M:%S.") + "%03d" % (ahora.microsecond // 1000),
                    ("%.3f" % (time.monotonic() - self._t0)).replace(".", ","),
                    dron, direccion, evento, detalle,
                    "" if bateria is None else bateria,
                    estado_vuelo or "",
                ])
                self._f.flush()
            except Exception:
                pass  # el registro nunca debe interrumpir el vuelo

    def cerrar(self):
        with self._lock:
            if self._f is not None:
                self._f.close()
                self._f = None
