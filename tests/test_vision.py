"""Pruebas de la detección de etiquetas con la cámara simulada (sin hardware)."""
import math

from pyparrot.panel.vision import FuenteSimulada, detectar, _detector


def test_posicion_y_rumbo_precisos():
    f = FuenteSimulada()
    f.PX_POR_CM = 8.0            # etiquetas de 40 px: aquí se mide la precisión del cálculo, no el tamaño límite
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


def test_estima_si_la_camara_esta_torcida():
    import math
    from pyparrot.panel.vision import estimar_inclinacion
    H, f = 250.0, 1000.0
    def etiquetas(tx, ty):
        res = []
        for x, y in [(-40, -40), (40, -40), (-40, 40), (40, 40)]:
            # profundidad de un punto del suelo con la cámara mirando tx° hacia +x y ty° hacia +y
            z = H * math.cos(math.radians(tx)) * math.cos(math.radians(ty)) + x * math.sin(math.radians(tx)) + y * math.sin(math.radians(ty))
            res.append({"x": x, "y": y, "lado_px": f * 5.0 / z})
        return res
    r = estimar_inclinacion(etiquetas(0, 0))
    assert abs(r["x"]) < 0.3 and abs(r["y"]) < 0.3
    r = estimar_inclinacion(etiquetas(5, -3))
    assert abs(r["x"] - 5) < 0.7 and abs(r["y"] + 3) < 0.7
    # dos etiquetas en fila horizontal: solo se puede medir el eje x
    r = estimar_inclinacion(etiquetas(4, 0)[:2])
    assert r["y"] is None and abs(r["x"] - 4) < 0.7
    assert estimar_inclinacion(etiquetas(0, 0)[:1]) is None


def test_imagen_congelada_no_cuenta_como_nueva(monkeypatch):
    import time as _t
    from pyparrot.panel import vision
    f = FuenteSimulada()
    ok, frame = f.leer()
    class Congelada:
        def read(self): _t.sleep(0.02); return True, frame.copy()
        def release(self): pass
    monkeypatch.setattr(vision, "abrir_camara", lambda i: Congelada())
    c = vision.Camara()
    c.iniciar("0")
    _t.sleep(2.0)
    est = c.estado()
    c.detener()
    vistas = {e["id"]: e for e in est["etiquetas"]}
    assert vistas, "la primera imagen sí se procesa"
    assert all(e["edad"] > 1.0 for e in vistas.values()), "las repetidas no refrescan las posiciones"
    assert "congelada" in (est["error"] or "")
    assert c.repetidas > 20
