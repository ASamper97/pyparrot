"""Pruebas de la detección de etiquetas con la cámara simulada (sin hardware)."""
import math

from pyparrot.panel.vision import FuenteSimulada, detectar, _detector


def test_posicion_y_rumbo_precisos():
    f = FuenteSimulada()
    casos = {1: (-60, 20, 0), 2: (0, 0, 90), 3: (45, -30, 200), 4: (60, 25, 315), 5: (-20, -35, 30)}
    for k, v in casos.items():
        f.drones[k] = list(v)
    ok, frame = f.leer()
    etiquetas, cm_por_px = detectar(frame, _detector())
    assert sorted(e["id"] for e in etiquetas) == [1, 2, 3, 4, 5]
    assert abs(cm_por_px - 1 / f.PX_POR_CM) < 0.005
    for e in etiquetas:
        x, y, r = casos[e["id"]]
        assert math.hypot(e["x"] - x, e["y"] - y) < 1.0                 # menos de 1 cm
        assert abs((e["rumbo"] - r + 180) % 360 - 180) < 2.0           # menos de 2 grados


def test_sin_etiquetas():
    import numpy as np
    etiquetas, escala = detectar(np.full((720, 1280, 3), 200, np.uint8), _detector())
    assert etiquetas == [] and escala is None


def test_ignora_numeros_no_impresos():
    f = FuenteSimulada()
    f.drones.clear()
    f.drones[3] = [0, 0, 0]
    f.drones[17] = [40, 0, 0]          # número que no viene en el PDF: se trata como fantasma
    ok, frame = f.leer()
    etiquetas, _ = detectar(frame, _detector())
    assert [e["id"] for e in etiquetas] == [3]
