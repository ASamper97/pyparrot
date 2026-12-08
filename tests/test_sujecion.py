"""
Pruebas de «Mantener posición» (fase 3, parte 3), sin hardware: drones simulados por Bluetooth y
cámara simulada con física (deriva hacia atrás, respuesta a la inclinación y retraso de imagen).
"""
import math
import threading
import time

import pytest

import pyparrot.networking.bleConnection as blec
from pyparrot.panel import simulador
from pyparrot.panel.controlador import Controlador
from pyparrot.panel.sujecion import ControlPosicion


# ---------------- el cálculo ----------------
def test_corrige_hacia_su_sitio_mire_donde_mire():
    # dron mirando a la derecha (90°) y su sitio a su derecha en el plano (x+): debe ir hacia delante
    c = ControlPosicion((10, 0))
    roll, pitch = c.paso(0, 0, 90, 0.0)
    assert pitch > 0 and abs(roll) <= 1
    # mismo dron, su sitio arriba en el plano (y+): eso es a su izquierda -> roll negativo
    c = ControlPosicion((0, 10))
    roll, pitch = c.paso(0, 0, 90, 0.0)
    assert roll < 0 and abs(pitch) <= 1
    # mirando hacia abajo (180°) y su sitio arriba: está detrás -> pitch negativo
    c = ControlPosicion((0, 10))
    roll, pitch = c.paso(0, 0, 180, 0.0)
    assert pitch < 0 and abs(roll) <= 1


def test_limita_la_inclinacion():
    c = ControlPosicion((500, 0))
    roll, pitch = c.paso(0, 0, 0, 0.0)
    assert math.hypot(roll, pitch) <= ControlPosicion.MAX_INCLINACION + 1


def test_frena_si_ya_va_hacia_su_sitio():
    c = ControlPosicion((0, 0))
    c.paso(0, -20, 0, 0.0)
    _, p1 = c.paso(0, -20, 0, 0.1)           # quieto a 20 cm
    c2 = ControlPosicion((0, 0))
    c2.paso(0, -24, 0, 0.0)
    _, p2 = c2.paso(0, -20, 0, 0.1)          # a 20 cm pero acercándose a 40 cm/s
    assert p2 < p1


# ---------------- con el panel ----------------
@pytest.fixture
def ctl(monkeypatch, tmp_path):
    pytest.importorskip("cv2")
    monkeypatch.setattr(blec, "BleakScanner", simulador.SimScanner)
    monkeypatch.setattr(blec, "BleakClient", simulador.SimClient)
    simulador.crear_drones(2)
    monkeypatch.chdir(tmp_path)
    c = Controlador(archivo_etiquetas=str(tmp_path / "d.json"), simulado=True)
    # una «página» que pregunta el estado como el navegador; si no, la vigilancia aterriza a todos
    fin = threading.Event()
    def pagina():
        while not fin.is_set():
            c.estado(pagina="prueba")
            time.sleep(0.5)
    threading.Thread(target=pagina, daemon=True).start()
    yield c
    fin.set()
    c.cerrar()


def esperar(cond, timeout=10):
    fin = time.monotonic() + timeout
    while time.monotonic() < fin:
        if cond():
            return True
        time.sleep(0.1)
    return False


def desvio_medio(ctl, address, p0, segundos):
    """Distancia media a p0 durante unos segundos (con toques el dron va y viene alrededor de su sitio)."""
    ds = []
    fin = time.monotonic() + segundos
    while time.monotonic() < fin:
        p = ctl.posicion_dron(address)
        ds.append(math.hypot(p["x"] - p0["x"], p["y"] - p0["y"]))
        time.sleep(0.1)
    return sum(ds) / len(ds)


def preparar(ctl):
    ctl.buscar(1)
    assert esperar(lambda: len(ctl.drones) == 2)
    a = sorted(ctl.drones)
    ctl.poner_etiqueta(a[0], "Dron 1")
    ctl.poner_etiqueta(a[1], "Dron 2")
    ctl.conectar(a)
    assert esperar(lambda: all(d.estado == "conectado" for d in ctl.drones.values()))
    assert ctl.camara_iniciar("sim")["ok"]
    assert esperar(lambda: ctl.posicion_dron(a[0]) is not None)
    return a


def test_no_se_activa_sin_camara(ctl):
    assert ctl.poner_sujecion(activa=True)["ok"] is False
    assert ctl.poner_sujecion(fuerza=7)["ok"] is False


def test_mantiene_su_sitio_frente_a_la_deriva(ctl):
    a = preparar(ctl)
    p0 = ctl.posicion_dron(a[0])
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    assert esperar(lambda: ctl.drones[a[0]].vuelo() == "hovering")
    time.sleep(5)
    d = ctl.drones[a[0]]
    assert d.control is not None and d.sujecion_estado == "corrigiendo"
    # sin corregir, en 9 s habría derivado unos 90 cm; corrigiendo por toques, va y viene alrededor de su sitio
    desvio = desvio_medio(ctl, a[0], p0, 4)
    print("desvío medio manteniendo posición: %.1f cm" % desvio)
    assert desvio < 12, desvio
    assert ctl.drones[a[0]].mambo is not None
    sd = list(simulador.DRONES.values())[0]
    assert any(f == 1 for f, *_ in sd.pcmd[-80:]), "debería estar dando toques (PCMD flag 1)"
    # al aterrizar deja de pilotar enseguida
    ctl.aterrizar([a[0]])
    assert esperar(lambda: ctl.drones[a[0]].vuelo() == "landed")
    assert ctl.drones[a[0]].control is None


def test_sin_mantener_posicion_deriva(ctl):
    a = preparar(ctl)
    p0 = ctl.posicion_dron(a[1])
    assert ctl.despegar([a[1]])["ok"]
    assert esperar(lambda: ctl.drones[a[1]].vuelo() == "hovering")
    time.sleep(2.0)
    p = ctl.posicion_dron(a[1])
    assert p is not None and math.hypot(p["x"] - p0["x"], p["y"] - p0["y"]) > 10     # ~10 cm/s hacia atrás
    sd = list(simulador.DRONES.values())[1]
    assert all(f == 0 for f, *_ in sd.pcmd), "sin «Mantener posición» solo se envían PCMD sin pilotaje"
    ctl.aterrizar(None)


def test_si_pierde_la_etiqueta_deja_de_corregir_y_aterriza(ctl):
    a = preparar(ctl)
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.sujecion_estado == "corrigiendo")
    ctl.camara.lectura = lambda n: None           # la cámara deja de ver las etiquetas
    assert esperar(lambda: d.sujecion_estado == "sin etiqueta", 2)
    assert esperar(lambda: not d._pilotando, 2)    # devuelve el control al Mambo
    assert esperar(lambda: d.vuelo() in ("landing", "landed"), 6)


def test_sin_etiqueta_aterriza_a_los_1_5_s(ctl):
    # umbral provisional del hito 3.3: deja de corregir enseguida y aterriza a los 1,5 s (antes 3 s)
    assert Controlador.SUJECION_PERDIDA_ATERRIZA == 1.5
    a = preparar(ctl)
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.sujecion_estado == "corrigiendo", 6)
    t0 = time.monotonic()
    ctl.camara.lectura = lambda n: None
    assert esperar(lambda: d.vuelo() in ("landing", "landed"), 4)
    tardo = time.monotonic() - t0
    print("de perder la etiqueta a aterrizar: %.2f s" % tardo)
    assert 1.4 <= tardo <= 2.5, tardo
    assert any("1.5 s sin ver su etiqueta" in e["texto"] for e in ctl.log_desde(0))


def test_si_se_aleja_demasiado_aterriza(ctl):
    a = preparar(ctl)
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.sujecion_estado == "corrigiendo")
    real = ctl.camara.lectura
    def lejos(n):
        e = real(n)
        if e is not None:
            e = dict(e, x=e["x"] + 80)
        return e
    ctl.camara.lectura = lejos
    assert esperar(lambda: d.vuelo() in ("landing", "landed"), 4)


def test_limite_de_alejamiento_40_cm(ctl):
    # umbral provisional del hito 3.3: a 25 cm de su sitio sigue volando; a 45 cm aterriza
    assert Controlador.SUJECION_MAX_DESVIO == 40.0
    a = preparar(ctl)
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.sujecion_estado == "corrigiendo", 6)
    objetivo = d.control.objetivo
    real = ctl.camara.lectura
    distancia = {"cm": 25.0}
    def vista(n):
        # la cámara «ve» el dron justo a esa distancia de su sitio (a su derecha)
        e = real(n)
        if e is not None:
            e = dict(e, x=objetivo[0] + distancia["cm"], y=objetivo[1])
        return e
    ctl.camara.lectura = vista
    time.sleep(2.0)
    assert d.vuelo() in ("hovering", "flying"), [e["texto"] for e in ctl.log_desde(0)][-3:]
    distancia["cm"] = 45.0
    assert esperar(lambda: d.vuelo() in ("landing", "landed"), 3)
    assert any("se ha alejado" in e["texto"] for e in ctl.log_desde(0))


def test_etiqueta_girada_45_se_corrige_con_fijar_orientacion(ctl):
    a = preparar(ctl)
    sim = ctl.camara.simulada
    sim.giro_etiqueta[1] = 45.0                  # Dron 1 con la etiqueta pegada en rombo (el morro sigue a 0°)
    assert esperar(lambda: abs(ctl.posicion_dron(a[0])["rumbo"] - 45) < 3)
    assert ctl.fijar_orientacion()["ok"]
    assert esperar(lambda: ctl.posicion_dron(a[0])["rumbo"] < 3 or ctl.posicion_dron(a[0])["rumbo"] > 357)
    # se guarda y se vuelve a aplicar al reiniciar la cámara
    assert ctl._leer_ajustes_camara()["giros"]["1"] == pytest.approx(45, abs=3)
    # y con la etiqueta girada, «Mantener posición» sigue funcionando
    p0 = ctl.posicion_dron(a[0])
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    assert esperar(lambda: ctl.drones[a[0]].vuelo() == "hovering")
    time.sleep(4)
    assert desvio_medio(ctl, a[0], p0, 3) < 12
    ctl.aterrizar(None)


def test_tamano_de_etiqueta(ctl):
    a = preparar(ctl)
    x5 = ctl.posicion_dron(a[0])["x"]
    assert ctl.camara_ajustes(4)["ok"]
    assert esperar(lambda: abs(ctl.posicion_dron(a[0])["x"] - x5 * 0.8) < 1.5)
    assert ctl.camara_ajustes("nada")["ok"] is False
    assert ctl.fijar_orientacion()["ok"]
    ctl.despegar([a[0]])
    assert esperar(lambda: ctl.drones[a[0]].en_vuelo())
    assert ctl.fijar_orientacion()["ok"] is False        # con drones en el aire no
    ctl.aterrizar(None)


def test_orientacion_al_reves_aterriza_enseguida(ctl):
    # la etiqueta del Dron 1 está girada 180° y no se ha fijado la orientación: la corrección empuja al revés
    a = preparar(ctl)
    ctl.camara.simulada.DERIVA_CM_S = 4.0       # el campo simulado mide 1,3 m de alto: con más deriva se sale antes
    ctl.camara.simulada.drones[1][:2] = [-45.0, 25.0]   # más hacia el centro (sin pisar la etiqueta del dron 2)
    time.sleep(0.5)
    ctl.camara.simulada.giro_etiqueta[1] = 180.0
    assert esperar(lambda: abs(ctl.posicion_dron(a[0])["rumbo"] - 180) < 3)
    p0 = ctl.posicion_dron(a[0])
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    # aterriza por la primera norma que salte: la de orientación (toques que lo alejan, con aviso de orientación)
    # o, desde el hito 3.3, la de 40 cm, que suele llegar antes y entonces no da la pista de la orientación
    ok = esperar(lambda: ctl.drones[a[0]].vuelo() in ("landing", "landed") and
                 any("la orientación" in e["texto"] or "se ha alejado" in e["texto"] for e in ctl.log_desde(0)), 20)
    assert ok, [e["texto"] for e in ctl.log_desde(0)][-4:]
    print([e["texto"] for e in ctl.log_desde(0)][-2:])
    p = ctl.posicion_dron(a[0])
    lejos = math.hypot(p["x"] - p0["x"], p["y"] - p0["y"])
    print("se alejó %.0f cm antes de cortar" % lejos)
    assert lejos < 60


def test_prueba_de_respuesta(ctl):
    a = preparar(ctl)
    ctl.camara.simulada.DERIVA_CM_S = 3.0      # la prueba dura ~17 s: con más deriva se sale del campo
    assert ctl.prueba_respuesta([a[0], a[1]])["ok"] is False          # solo un dron
    ctl.poner_sujecion(activa=True)
    assert ctl.prueba_respuesta([a[0]])["ok"] is False                 # con «Mantener posición» activado no
    ctl.poner_sujecion(activa=False)
    assert ctl.prueba_respuesta([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.prueba_activa, 3)
    assert esperar(lambda: not d.prueba_activa, 40)
    assert esperar(lambda: d.vuelo() == "landed", 8)
    textos = [e["texto"] for e in ctl.log_desde(0)]
    print("\n".join(t for t in textos if "prueba de respuesta" in t))
    res = ctl.ultima_prueba[a[0]]
    assert res["veredicto"] == "bien" and abs(res["giro"]) < 20, res     # el simulador responde bien


def test_prueba_detecta_respuesta_al_reves(ctl):
    # etiqueta girada 180° sin «Fijar orientación»: la prueba debe decir que responde al revés
    a = preparar(ctl)
    ctl.camara.simulada.DERIVA_CM_S = 3.0      # la prueba dura ~17 s: con más deriva se sale del campo
    ctl.camara.simulada.giro_etiqueta[1] = 180.0
    assert esperar(lambda: abs(ctl.posicion_dron(a[0])["rumbo"] - 180) < 3)
    assert ctl.prueba_respuesta([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.prueba_activa, 3)
    assert esperar(lambda: not d.prueba_activa, 40)
    res = ctl.ultima_prueba[a[0]]
    print(res["texto"])
    assert res["veredicto"] == "al_reves" and abs(abs(res["giro"]) - 180) < 20, res


def test_mantener_espera_a_que_pase_el_tiron(ctl):
    a = preparar(ctl)
    assert ctl.poner_sujecion(activa=True)["ok"]
    assert ctl.despegar([a[0]])["ok"]
    d = ctl.drones[a[0]]
    assert esperar(lambda: d.vuelo() == "hovering")
    time.sleep(0.8)
    assert d.sujecion_estado == "esperando" and d.control is None      # aún no corrige
    assert esperar(lambda: d.sujecion_estado == "corrigiendo", 5)
    ctl.aterrizar(None)


def test_prueba_girada_60_y_aplicar_resultado(ctl):
    # etiqueta pegada girada 60°: la prueba lo mide, «Aplicar resultado» lo corrige y la siguiente sale bien
    a = preparar(ctl)
    ctl.camara.simulada.DERIVA_CM_S = 3.0      # la prueba dura ~17 s: con más deriva se sale del campo
    ctl.camara.simulada.giro_etiqueta[1] = 60.0
    d = ctl.drones[a[0]]
    assert ctl.prueba_respuesta([a[0]])["ok"]
    assert esperar(lambda: d.prueba_activa, 3) and esperar(lambda: not d.prueba_activa, 40)
    res = ctl.ultima_prueba[a[0]]
    print(res["texto"])
    assert res["veredicto"] == "girado" and abs(res["giro"] + 60) < 15, res
    assert esperar(lambda: d.vuelo() == "landed", 8)
    # el dron simulado se ha movido: se devuelve al centro del campo para la segunda prueba
    ctl.camara.simulada.drones[1][:2] = [-45.0, 25.0]      # (sin pisar la etiqueta del dron 2)
    assert ctl.aplicar_prueba([a[0]])["ok"]
    time.sleep(1)
    r = ctl.prueba_respuesta([a[0]])
    assert r["ok"], r
    assert esperar(lambda: d.prueba_activa, 3) and esperar(lambda: not d.prueba_activa, 40)
    res = ctl.ultima_prueba[a[0]]
    print(res["texto"])
    assert res["veredicto"] == "bien", res


def test_analisis_detecta_un_eje_invertido():
    # datos sintéticos: delante responde bien, derecha responde al revés (espejo)
    from pyparrot.panel.controlador import analizar_respuesta
    muestras, x, y, vx, vy, t = [], 0.0, 0.0, 3.0, 5.0, 0.0
    plan = [("espera", 0, 0, 1.5), ("delante", 0, 30, 1.0), ("pausa", 0, 0, 2.0), ("derecha", 30, 0, 1.0), ("pausa", 0, 0, 1.0)]
    hist = []
    for fase, roll, pitch, dur in plan:
        fin = t + dur
        while t < fin:
            hist.append((t, roll, pitch))
            # respuesta con 0,3 s de retraso; rumbo 0: delante = +y, derecha = +x; el eje derecha va AL REVÉS
            r_, p_ = next(((r, p) for (tt, r, p) in reversed(hist) if tt <= t - 0.3), (0, 0))
            vx += (-1.5 * r_) * 0.033
            vy += (1.5 * p_) * 0.033
            x += vx * 0.033; y += vy * 0.033; t += 0.033
            muestras.append((t, fase, round(x, 1), round(y, 1), 0.0, roll, pitch))
    res = analizar_respuesta(muestras, 30, 1.0)
    print(res["texto"])
    assert res["veredicto"] == "espejo", res


def test_analisis_ida_y_vuelta_cancela_el_tiron():
    # el dron tiene una deriva propia que lo empuja hacia atrás todo el rato (más fuerte que la respuesta):
    # mirando solo "delante" parecería que va al revés; con delante/atrás se cancela y sale "bien"
    from pyparrot.panel.controlador import analizar_respuesta
    muestras, x, y, vx, vy, t = [], 0.0, 0.0, 0.0, 0.0, 0.0
    plan = [("espera", 0, 0, 1.0)]
    for fase, r, p in (("delante", 0, 30), ("atras", 0, -30), ("derecha", 30, 0), ("izquierda", -30, 0)):
        plan += [(fase, r, p, 1.0), ("pausa", 0, 0, 2.0)]
    hist = []
    for fase, roll, pitch, dur in plan:
        fin = t + dur
        while t < fin:
            hist.append((t, roll, pitch))
            r_, p_ = next(((r, p) for (tt, r, p) in reversed(hist) if tt <= t - 0.3), (0, 0))
            tiron = -25.0                                    # cm/s² hacia -y todo el vuelo
            vx += (0.6 * r_) * 0.033
            vy += (0.6 * p_ + tiron) * 0.033
            x += vx * 0.033; y += vy * 0.033; t += 0.033
            muestras.append((t, fase, round(x, 1), round(y, 1), 0.0, roll, pitch))
    res = analizar_respuesta(muestras, 30, 1.0)
    print(res["texto"])
    assert res["veredicto"] == "bien", res
