"""
Visión (fase 3, parte 1): una cámara cenital ve las etiquetas ArUco de los drones.

- Lee una cámara (webcam, o el iPhone a través de Camo/DroidCam, que aparece como webcam).
- Busca las etiquetas (diccionario ArUco 4x4_50, las del PDF de etiquetas).
- Para cada etiqueta da su posición en centímetros respecto al centro de la imagen y su rumbo
  (hacia dónde apunta la flecha DELANTE), usando el tamaño conocido de la etiqueta (5 cm) como escala.
- Genera el vídeo con las marcas dibujadas para verlo en el panel.

Aún no corrige la deformación de la lente (eso es la parte 2: calibración con el tablero).
"""
import collections
import math
import sys
import threading
import time

import cv2
import numpy as np

DICCIONARIO = cv2.aruco.DICT_4X4_50
LADO_ETIQUETA_CM = 5.0
# solo los números que vienen impresos en el PDF; cualquier otro es una detección fantasma
IDS_VALIDOS = frozenset(range(1, 10))


def _detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICCIONARIO), params)


def detectar(frame, detector, lado_cm=LADO_ETIQUETA_CM, ids_validos=IDS_VALIDOS):
    """
    :return: (etiquetas, cm_por_px) donde etiquetas es una lista de dicts
             {id, x, y, rumbo, px, py, lado_px} con x a la derecha, y hacia arriba (cm, desde el centro
             de la imagen) y rumbo en grados (0 = arriba en la imagen, sentido horario).
    """
    gris = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    esquinas, ids, _ = detector.detectMarkers(gris)
    # según la versión de OpenCV, "ninguna etiqueta" llega como None o como un array vacío
    if ids is None or len(ids) == 0:
        return [], None
    alto, ancho = gris.shape[:2]
    cx0, cy0 = ancho / 2.0, alto / 2.0
    crudas = []
    lados = []
    for c, mid in zip(esquinas, ids.flatten()):
        if ids_validos is not None and int(mid) not in ids_validos:
            continue
        p = c.reshape(4, 2)          # sup-izq, sup-der, inf-der, inf-izq (según la propia etiqueta)
        centro = p.mean(axis=0)
        frente = (p[0] + p[1]) / 2.0 - (p[3] + p[2]) / 2.0     # de abajo a arriba de la etiqueta = DELANTE
        rumbo = (math.degrees(math.atan2(frente[0], -frente[1])) + 360) % 360
        lado = float(np.mean([np.linalg.norm(p[i] - p[(i + 1) % 4]) for i in range(4)]))
        lados.append(lado)
        crudas.append((int(mid), centro, rumbo, lado, p))
    if not crudas:
        return [], None
    cm_por_px = lado_cm / float(np.median(lados))
    etiquetas = []
    for mid, centro, rumbo, lado, p in crudas:
        # cada etiqueta con su propia escala: un dron en el aire está más cerca de la cámara y se ve
        # más grande; medirlo con su tamaño da su posición real aunque los demás estén en el suelo
        escala = lado_cm / lado
        etiquetas.append({
            "id": mid,
            "x": round(float(centro[0] - cx0) * escala, 1),
            "y": round(float(cy0 - centro[1]) * escala, 1),
            "rumbo": round(float(rumbo), 1),
            "px": float(centro[0]), "py": float(centro[1]),
            "lado_px": round(lado, 1),
            "esquinas": p,
        })
    return etiquetas, cm_por_px


def estimar_inclinacion(etiquetas, altura_cm=250.0, separacion_min_cm=15.0):
    """
    Con varias etiquetas EN EL SUELO, estima cuánto está inclinada la cámara.
    Si la cámara mira recta hacia abajo, todas las etiquetas se ven del mismo tamaño. Si está
    inclinada, las del lado hacia el que mira quedan más lejos y se ven más pequeñas.
    La distancia de cada una es proporcional a 1/tamaño; se ajusta un plano distancia = a + bx·x + by·y
    y la pendiente da el ángulo. Devuelve {"x": grados o None, "y": grados o None, "n": etiquetas}:
    x > 0 = la cámara mira hacia la derecha de la imagen; y > 0 = hacia arriba de la imagen.
    """
    if len(etiquetas) < 2:
        return None
    xs = np.array([e["x"] for e in etiquetas], float)
    ys = np.array([e["y"] for e in etiquetas], float)
    inv = np.array([1.0 / e["lado_px"] for e in etiquetas], float)
    z = altura_cm * inv / inv.mean()
    columnas, ejes = [np.ones_like(xs)], []
    if xs.std() >= separacion_min_cm:
        columnas.append(xs - xs.mean()); ejes.append("x")
    if ys.std() >= separacion_min_cm:
        columnas.append(ys - ys.mean()); ejes.append("y")
    if not ejes or len(etiquetas) < len(columnas):
        return None
    coef = np.linalg.lstsq(np.stack(columnas, 1), z, rcond=None)[0]
    res = {"x": None, "y": None, "n": len(etiquetas)}
    for eje, b in zip(ejes, coef[1:]):
        res[eje] = math.degrees(math.asin(max(-0.9, min(0.9, float(b)))))
    return res


def dibujar(frame, etiquetas, nombres=None):
    """Marca cada etiqueta: contorno, número y flecha de rumbo. Y una cruz en el centro de la imagen."""
    nombres = nombres or {}
    alto, ancho = frame.shape[:2]
    c0 = (ancho // 2, alto // 2)
    cv2.drawMarker(frame, c0, (209, 111, 31), cv2.MARKER_CROSS, 60, 2)          # azul: centro = 0,0 del plano
    cv2.circle(frame, c0, 40, (209, 111, 31), 1, cv2.LINE_AA)
    for e in etiquetas:
        p = e["esquinas"].astype(int)
        cv2.polylines(frame, [p.reshape(-1, 1, 2)], True, (80, 159, 14), 2)         # verde
        c = (int(e["px"]), int(e["py"]))
        r = math.radians(e["rumbo"])
        largo = max(30, int(e["lado_px"] * 1.4))
        punta = (int(c[0] + largo * math.sin(r)), int(c[1] - largo * math.cos(r)))
        cv2.arrowedLine(frame, c, punta, (240, 240, 240), 3, tipLength=0.3)          # blanco
        texto = nombres.get(e["id"], "Etiqueta %d" % e["id"])
        cv2.putText(frame, texto, (c[0] + 12, c[1] + int(e["lado_px"])), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(frame, texto, (c[0] + 12, c[1] + int(e["lado_px"])), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return frame


class FuenteSimulada:
    """
    Cámara simulada: suelo con motas y una etiqueta por dron simulado, con una física sencilla:
    - Con el Mambo pilotándose solo (sin órdenes de inclinación), deriva hacia atrás a ~20 cm/s,
      como los Mambo reales sobre vuestro suelo.
    - Con órdenes de inclinación (PCMD con flag 1), acelera según roll/pitch, con rozamiento y con
      un pequeño empuje constante hacia atrás (el mismo defecto, visto como aceleración).
    - La imagen llega con un retraso, como la de un móvil por wifi.
    """
    PX_POR_CM = 5.5              # 1280 px = 2,3 m de ancho, parecido a la cámara real
    DERIVA_CM_S = 10.0          # deriva hacia atrás con el Mambo pilotándose solo (vuelos reales: 5-15 cm/s)
    ACEL_POR_PCT = 2.6          # cm/s² por cada % de inclinación ordenada
    ROZAMIENTO = 0.8            # 1/s
    EMPUJE_ATRAS = 8.0          # cm/s² hacia atrás (con inclinación 0 iría a 10 cm/s, como en los vuelos reales)
    RETRASO_S = 0.15            # retraso de la imagen

    def __init__(self, ancho=1280, alto=720):
        self.ancho, self.alto = ancho, alto
        rng = np.random.default_rng(1)
        fondo = np.full((alto, ancho, 3), 215, np.uint8)
        for _ in range(9000):
            x, y = int(rng.integers(0, ancho)), int(rng.integers(0, alto))
            g = int(rng.integers(40, 160))
            cv2.circle(fondo, (x, y), int(rng.integers(1, 4)), (g, g, g), -1)
        self.fondo = fondo
        self.dic = cv2.aruco.getPredefinedDictionary(DICCIONARIO)
        # por dron: x, y (cm), rumbo (grados), vx, vy (cm/s). En fila, mirando hacia arriba.
        self.drones = {i: [(-60 + 30 * (i - 1)), 0.0, 0.0, 0.0, 0.0] for i in range(1, 6)}
        self.t = time.monotonic()
        self._historia = collections.deque(maxlen=60)    # (t, {num: (x, y, rumbo)}) para el retraso
        self.giro_etiqueta = {}                          # num -> grados que está girada la etiqueta en el dron

    @staticmethod
    def _sim(numero):
        try:
            from pyparrot.panel import simulador
            lista = list(simulador.DRONES.values())
            return lista[numero - 1] if numero <= len(lista) else None
        except Exception:
            return None

    def _volando(self, numero):
        sd = self._sim(numero)
        return sd is not None and sd.state in (1, 2, 3, 4)

    def _mover(self, num, d, dt, ahora):
        while len(d) < 5:
            d.append(0.0)
        sd = self._sim(num)
        if sd is None or sd.state not in (2, 3, 4):     # en el suelo o despegando: quieto (despega recto)
            d[3] = d[4] = 0.0
            return
        r = math.radians(d[2])
        fx, fy = math.sin(r), math.cos(r)            # delante
        rx, ry = math.cos(r), -math.sin(r)           # derecha
        sd = self._sim(num)
        pc = getattr(sd, "ultimo_pcmd", None)
        if pc is not None and ahora - pc[0] < 0.35 and pc[1] == 1:
            _, _, roll, pitch = pc
            ax = self.ACEL_POR_PCT * (pitch * fx + roll * rx) - self.EMPUJE_ATRAS * fx - self.ROZAMIENTO * d[3]
            ay = self.ACEL_POR_PCT * (pitch * fy + roll * ry) - self.EMPUJE_ATRAS * fy - self.ROZAMIENTO * d[4]
            d[3] += ax * dt
            d[4] += ay * dt
        else:
            # el Mambo se pilota solo: tiende a ir hacia atrás a velocidad constante
            k = min(1.0, 2.0 * dt)
            d[3] += (-self.DERIVA_CM_S * fx - d[3]) * k
            d[4] += (-self.DERIVA_CM_S * fy - d[4]) * k
        d[0] += d[3] * dt
        d[1] += d[4] * dt

    def leer(self):
        ahora = time.monotonic()
        dt, self.t = min(0.2, ahora - self.t), ahora
        for num, d in self.drones.items():
            self._mover(num, d, dt, ahora)
        self._historia.append((ahora, {n: (d[0], d[1], d[2]) for n, d in self.drones.items()}))
        # se pinta lo que había hace RETRASO_S segundos
        vista = self._historia[0][1]
        for t, pos in self._historia:
            if t <= ahora - self.RETRASO_S:
                vista = pos
            else:
                break
        frame = self.fondo.copy()
        # una cámara real nunca da dos imágenes idénticas (ruido del sensor): se imita con un píxel que cambia
        self._n = getattr(self, "_n", 0) + 1
        frame[0, 0, 0] = self._n % 256
        for num, pos in vista.items():
            g = self.giro_etiqueta.get(num, 0.0)
            self._pintar(frame, num, (pos[0], pos[1], pos[2] + g))
        time.sleep(1 / 20.0)
        return True, frame

    def _pintar(self, frame, num, d):
        lado = int(LADO_ETIQUETA_CM * self.PX_POR_CM)
        celda = lado // 6
        img = cv2.aruco.generateImageMarker(self.dic, num, lado)
        img = cv2.copyMakeBorder(img, celda, celda, celda, celda, cv2.BORDER_CONSTANT, value=255)
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        n = img.shape[0]
        cx = self.ancho / 2 + d[0] * self.PX_POR_CM
        cy = self.alto / 2 - d[1] * self.PX_POR_CM
        M = cv2.getRotationMatrix2D((n / 2, n / 2), -d[2], 1.0)
        M[0, 2] += cx - n / 2
        M[1, 2] += cy - n / 2
        mascara = cv2.warpAffine(np.full((n, n), 255, np.uint8), M, (self.ancho, self.alto))
        rot = cv2.warpAffine(img, M, (self.ancho, self.alto))
        frame[mascara > 0] = rot[mascara > 0]

    def reiniciar(self):
        self.__init__(self.ancho, self.alto)

    def release(self):
        pass


def abrir_camara(indice):
    """Abre una webcam (o el iPhone a través de Camo/DroidCam) en 1280x720."""
    if sys.platform == "win32":
        cap = cv2.VideoCapture(indice, cv2.CAP_DSHOW)
        if not cap.isOpened():
            cap = cv2.VideoCapture(indice, cv2.CAP_MSMF)
    else:
        cap = cv2.VideoCapture(indice)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    ok, _ = cap.read()
    if not ok:
        cap.release()
        return None
    return cap


def buscar_camaras(maximo=5):
    """Prueba los índices 0..maximo-1 y devuelve los que dan imagen (con su resolución)."""
    encontradas = []
    for i in range(maximo):
        cap = abrir_camara(i)
        if cap is None:
            continue
        ancho = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        alto = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        cap.release()
        encontradas.append({"indice": i, "resolucion": "%dx%d" % (ancho, alto)})
    return encontradas


class Camara:
    """Hilo que lee la cámara, detecta etiquetas y guarda el último resultado y la última imagen (JPEG)."""

    def __init__(self, al_detectar=None):
        self.al_detectar = al_detectar      # callback(etiquetas) en cada imagen
        self.nombres = {}                   # id de etiqueta -> nombre a mostrar en el vídeo
        self._hilo = None
        self._parar = threading.Event()
        self._cv = threading.Condition()
        self._jpeg = None
        self._n_jpeg = 0
        self.fuente = None
        self.activa = False
        self.error = None
        self.fps = 0.0
        self.ancho = self.alto = 0
        self.cm_por_px = None
        self._crudo = None                  # última imagen sin marcas, para "Guardar foto"
        self.etiquetas = {}                 # id -> dict con su última detección y 'visto' (monotonic)
        self.inclinacion = None             # {"x", "y", "n"} suavizado, con etiquetas en el suelo
        self._t_inclinacion = 0.0
        self.repetidas = 0                  # imágenes descartadas por ser idénticas a la anterior
        self.repetidas_s = 0.0              # ...por segundo: muchas = la cámara manda pocas imágenes nuevas
        self.ms_por_imagen = 0.0            # lo que tarda el panel en procesar cada imagen nueva
        self.lado_cm = LADO_ETIQUETA_CM     # tamaño real del cuadrado negro impreso
        self.giros = {}                     # id -> grados que está girada la etiqueta respecto al morro
        self.ids_excluir_nivel = set()      # etiquetas de drones: no están en el suelo, no cuentan para nivelar

    # ---------- control ----------
    def iniciar(self, fuente):
        self.detener()
        self.error = None
        self.fuente = fuente
        self._parar.clear()
        self._hilo = threading.Thread(target=self._bucle, name="camara", daemon=True)
        self._hilo.start()

    def detener(self):
        self._parar.set()
        if self._hilo is not None:
            self._hilo.join(3)
        self._hilo = None
        self.activa = False

    # ---------- lectura ----------
    def ultimo_jpeg(self, despues_de=0, espera=1.0):
        with self._cv:
            if self._n_jpeg <= despues_de:
                self._cv.wait(espera)
            return self._n_jpeg, self._jpeg

    def estado(self):
        ahora = time.monotonic()
        return {
            "activa": self.activa,
            "fuente": self.fuente,
            "error": self.error,
            "fps": round(self.fps, 1),
            "resolucion": "%dx%d" % (self.ancho, self.alto) if self.ancho else None,
            "cm_por_px": round(self.cm_por_px, 3) if self.cm_por_px else None,
            "zona_cm": [round(self.ancho * self.cm_por_px), round(self.alto * self.cm_por_px)]
            if self.cm_por_px and self.ancho else None,
            "lado_cm": self.lado_cm,
            "repetidas": self.repetidas,
            "repetidas_s": round(self.repetidas_s, 1),
            "ms_por_imagen": round(self.ms_por_imagen, 0),
            "giros": {str(k): v for k, v in self.giros.items()},
            "inclinacion": ({k: (round(v, 1) if isinstance(v, float) else v) for k, v in self.inclinacion.items()}
                            if self.inclinacion and ahora - self._t_inclinacion < 1.5 else None),
            "etiquetas": [{"id": e["id"], "x": e["x"], "y": e["y"], "rumbo": e["rumbo"],
                           "edad": round(ahora - e["visto"], 2)}
                          for e in sorted(self.etiquetas.values(), key=lambda e: e["id"])],
        }

    def _medir_inclinacion(self, etiquetas, ahora):
        try:
            nueva = estimar_inclinacion([e for e in etiquetas if e["id"] not in self.ids_excluir_nivel])
        except Exception:
            nueva = None
        if nueva is None:
            if ahora - self._t_inclinacion > 1.5:
                self.inclinacion = None
            return
        vieja = self.inclinacion if ahora - self._t_inclinacion < 1.5 else None
        self._t_inclinacion = ahora
        res = {"n": nueva["n"]}
        for eje in ("x", "y"):
            v = nueva[eje]
            if v is None:
                res[eje] = None
            elif vieja is None or vieja.get(eje) is None:
                res[eje] = v
            else:
                res[eje] = 0.85 * vieja[eje] + 0.15 * v
        self.inclinacion = res

    def lectura(self, numero):
        """Última detección de una etiqueta con su marca de tiempo ('visto', monotonic), o None."""
        e = self.etiquetas.get(numero)
        if e is None:
            return None
        return {"x": e["x"], "y": e["y"], "rumbo": e["rumbo"], "visto": e["visto"]}

    def posicion(self, numero, max_edad=0.5):
        e = self.etiquetas.get(numero)
        if e is None or time.monotonic() - e["visto"] > max_edad:
            return None
        return {"x": e["x"], "y": e["y"], "rumbo": e["rumbo"]}

    def guardar_foto(self, ruta):
        """Guarda la última imagen tal como llega de la cámara (PNG, sin compresión ni marcas)."""
        crudo = self._crudo
        if crudo is None:
            return False
        return bool(cv2.imwrite(ruta, crudo))

    # ---------- hilo ----------
    def _bucle(self):
        detector = _detector()
        cap = None
        try:
            if self.fuente == "sim":
                cap = self.simulada = FuenteSimulada()
            else:
                cap = abrir_camara(int(self.fuente))
            if cap is None:
                self.error = "No se pudo abrir la cámara %s" % self.fuente
                return
            self.activa = True
            t_fps, n, rep0, ms = time.monotonic(), 0, self.repetidas, 0.0
            muestra_previa, t_ultima_nueva = None, time.monotonic()
            while not self._parar.is_set():
                ok, frame = cap.read() if not isinstance(cap, FuenteSimulada) else cap.leer()
                if not ok or frame is None:
                    self.error = "La cámara no da imagen"
                    time.sleep(0.2)
                    continue
                # imagen repetida: el controlador de la cámara entrega el mismo fotograma otra vez (vídeo por wifi
                # a tirones, o congelado). Una imagen real nueva nunca es idéntica byte a byte (ruido del sensor).
                # Si se tomara por nueva, las posiciones viejas parecerían actuales: se descarta.
                muestra = frame[::16, ::16].copy()
                if muestra_previa is not None and np.array_equal(muestra, muestra_previa):
                    self.repetidas += 1
                    if time.monotonic() - t_ultima_nueva > 1.0:
                        self.error = "La imagen de la cámara está congelada: no llegan imágenes nuevas"
                    time.sleep(0.005)
                    continue
                muestra_previa, t_ultima_nueva = muestra, time.monotonic()
                self.error = None
                t_proc = time.perf_counter()
                self.alto, self.ancho = frame.shape[:2]
                etiquetas, cm_por_px = detectar(frame, detector, self.lado_cm)
                ahora = time.monotonic()
                giros = self.giros
                for e in etiquetas:
                    # el rumbo del dron = el de la etiqueta menos lo girada que se pegó ("Fijar orientación")
                    e["rumbo_crudo"] = e["rumbo"]
                    e["rumbo"] = round((e["rumbo"] - giros.get(e["id"], 0.0)) % 360.0, 1)
                if cm_por_px and math.isfinite(cm_por_px):
                    # escala suavizada (todas las etiquetas a la misma altura)
                    self.cm_por_px = cm_por_px if self.cm_por_px is None else 0.8 * self.cm_por_px + 0.2 * cm_por_px
                for e in etiquetas:
                    e["visto"] = ahora
                    self.etiquetas[e["id"]] = e
                self._medir_inclinacion(etiquetas, ahora)
                if self.al_detectar is not None:
                    try:
                        self.al_detectar(etiquetas)
                    except Exception:
                        pass
                self._crudo = frame.copy()
                dibujar(frame, etiquetas, self.nombres)
                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with self._cv:
                        self._jpeg = buf.tobytes()
                        self._n_jpeg += 1
                        self._cv.notify_all()
                n += 1
                ms += (time.perf_counter() - t_proc) * 1000
                if ahora - t_fps >= 1.0:
                    self.fps = n / (ahora - t_fps)
                    self.repetidas_s = (self.repetidas - rep0) / (ahora - t_fps)
                    self.ms_por_imagen = ms / max(n, 1)
                    t_fps, n, rep0, ms = ahora, 0, self.repetidas, 0.0
        except Exception as e:
            self.error = str(e)
        finally:
            self.activa = False
            try:
                if cap is not None:
                    cap.release()
            except Exception:
                pass
