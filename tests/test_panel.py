"""
Pruebas del controlador del panel con drones simulados (sin hardware).
Run with:  python -m pytest tests/test_panel.py -v
"""
import time

import pytest

import pyparrot.networking.bleConnection as blec
from pyparrot.panel import simulador
from pyparrot.panel.controlador import Controlador


@pytest.fixture
def ctl(monkeypatch, tmp_path):
    monkeypatch.setattr(blec, "BleakScanner", simulador.SimScanner)
    monkeypatch.setattr(blec, "BleakClient", simulador.SimClient)
    simulador.crear_drones(3)
    monkeypatch.chdir(tmp_path)
    c = Controlador(archivo_etiquetas=str(tmp_path / "d.json"), simulado=True)
    yield c
    c.cerrar()


def esperar(cond, timeout=8):
    fin = time.monotonic() + timeout
    while time.monotonic() < fin:
        if cond():
            return True
        time.sleep(0.1)
    return False


def todos(c, campo, valor):
    return all(d[campo] == valor for d in c.estado()["drones"])


def test_buscar_conectar_vuelo_de_prueba(ctl):
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 3)
    addrs = list(ctl.drones)
    assert ctl.despegar(addrs)["ok"] is False          # no conectados: no despega
    ctl.conectar(addrs)
    assert esperar(lambda: todos(ctl, "vuelo", "landed"))
    assert ctl.despegar(addrs, segundos=1)["ok"]
    assert esperar(lambda: todos(ctl, "vuelo", "hovering"))
    assert esperar(lambda: todos(ctl, "vuelo", "landed"), timeout=10)   # aterrizan solos
    # el registro CSV tiene conexión, orden de despegue y cambios de estado de cada dron
    leer = lambda: open(ctl.registro.ruta, encoding="utf-8-sig").read()
    esperar(lambda: "landing -> landed" in leer(), timeout=3)   # el hilo del dron lo anota un instante después
    texto = leer()
    for palabra in ("busqueda", "conectado", "orden_despegue", "landed -> takingoff", "takingoff -> hovering",
                    "hovering -> landing", "landing -> landed", "fin_vuelo_prueba"):
        assert palabra in texto, palabra


def test_aterrizar_todos_y_bateria_baja(ctl):
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 3)
    addrs = list(ctl.drones)
    ctl.conectar(addrs)
    assert esperar(lambda: todos(ctl, "vuelo", "landed"))
    ctl.despegar(addrs)
    assert esperar(lambda: todos(ctl, "vuelo", "hovering"))
    ctl.aterrizar(None)
    assert esperar(lambda: todos(ctl, "vuelo", "landed"))

    simulador.DRONES[addrs[0]].battery = 10
    assert esperar(lambda: ctl.drones[addrs[0]].bateria() == 10, timeout=5)
    r = ctl.despegar(addrs)
    assert r["ok"] is False and "batería" in r["error"]


def test_vigilancia_aterriza_si_la_pagina_no_responde(ctl):
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 3)
    addrs = list(ctl.drones)
    ctl.conectar(addrs)
    assert esperar(lambda: todos(ctl, "vuelo", "landed"))
    ctl.despegar(addrs)
    assert esperar(lambda: all(d.vuelo() == "hovering" for d in ctl.drones.values()))
    # no llamamos a estado() durante 8 s: la vigilancia debe aterrizar
    time.sleep(8)
    assert all(d.vuelo() == "landed" for d in ctl.drones.values())


def test_cuenta_pestanas_abiertas(ctl):
    assert ctl.estado("a")["pestanas"] == 1
    assert ctl.estado("b")["pestanas"] == 2
    time.sleep(3.5)
    assert ctl.estado("b")["pestanas"] == 1     # la pestaña "a" se cerró


def test_calibrar_solo_en_tierra(ctl):
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 3)
    addrs = list(ctl.drones)
    assert ctl.calibrar(addrs)["ok"] is False          # aún no conectados
    ctl.conectar(addrs)
    assert esperar(lambda: todos(ctl, "vuelo", "landed"))
    assert ctl.calibrar(addrs)["ok"] is True
    assert esperar(lambda: any("calibrado" in l["texto"] for l in ctl.log_desde(0)))


def test_mantener_enlace_no_mueve_el_dron(ctl):
    import threading
    activo = {"si": True}
    def pagina():
        while activo["si"]:
            ctl.estado("test")
            time.sleep(0.5)
    threading.Thread(target=pagina, daemon=True).start()
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 3)
    a = list(ctl.drones)[0]
    ctl.conectar([a])
    assert esperar(lambda: ctl.drones[a].vuelo() == "landed")
    time.sleep(1.6)
    pcmd = simulador.DRONES[a].pcmd
    assert len(pcmd) >= 2                                   # ~2 por segundo
    assert all(x == (0, 0, 0, 0, 0) for x in pcmd)          # flag 0 y todo a cero: no pilota
    activo["si"] = False


def test_guardar_foto_de_la_camara(ctl):
    import os
    import cv2
    assert ctl.camara_foto()["ok"] is False                 # sin cámara no hay foto
    assert ctl.camara_iniciar("sim")["ok"]
    assert esperar(lambda: ctl.camara.activa and ctl.camara._crudo is not None)
    r = ctl.camara_foto()
    assert r["ok"] and os.path.exists(r["ruta"])
    img = cv2.imread(r["ruta"])
    assert img.shape[:2] == (ctl.camara.alto, ctl.camara.ancho)
    ctl.camara_detener()
