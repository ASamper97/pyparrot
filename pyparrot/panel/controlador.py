"""
Controlador del enjambre para el panel web.

Cada dron tiene su propio hilo con una cola de órdenes. El hilo envía las órdenes de una
en una y, mientras no hay órdenes, llama a smart_sleep() para seguir recibiendo batería y
estado de vuelo. Así la página web solo encola órdenes y lee el estado; nunca se bloquea.

Seguridad:
- No se despega si un dron seleccionado no está conectado, está en vuelo o tiene poca batería.
- Aterrizar y cortar motores pasan por delante de cualquier otra orden pendiente.
- El aterrizaje se reintenta hasta que el dron informa de que está aterrizando o en tierra.
- Si la página deja de comunicarse con el servidor varios segundos con drones en vuelo,
  se ordena aterrizar a todos.
"""
import asyncio
import collections
import json
import math
import os
import re
import threading
import time

import pyparrot.networking.bleConnection as blec
from pyparrot.panel.registro import Registro
from pyparrot.Minidrone import Mambo
from pyparrot.panel.sujecion import ControlPosicion, ControlToques

FLYING = ("takingoff", "hovering", "flying")
ESTADOS_ES = {"landed": "en tierra", "takingoff": "despegando", "hovering": "en el aire", "flying": "volando",
              "landing": "aterrizando", "emergency": "en emergencia", "rolling": "rodando", "init": "iniciando"}
MINIDRONE_NAMES = ("Mambo", "Swing")
# prefijos de dirección Bluetooth de Parrot y nombres de otros minidrones Parrot, para el diagnóstico
PARROT_PREFIJOS = ("E0:14", "D0:3A", "A0:14:3D", "90:03:B7", "90:3A:E6", "00:12:1C", "00:26:7E")
OTROS_PARROT = ("RS_", "Travis", "Mars", "Maclan", "Blaze", "Orak", "NewZ", "Swat")


# inclinación máxima que se deja configurada en cada Mambo (de fábrica puede venir a 5°)
INCLINACION_MAXIMA_DESEADA = 12

class Dron:
    def __init__(self, address, name, controlador):
        self.address = address
        self.name = name
        self.c = controlador
        self.rssi = None
        self.estado = "desconectado"     # desconectado, conectando, conectado, error
        self.error = None
        self.mambo = None
        self._ordenes = collections.deque()
        self._cv = threading.Condition()
        self._parar = False
        self._hilo = None
        self._aterrizar_hasta = 0.0
        self._ultimo_aterrizar = 0.0
        self._compensando = False      # si en la última vuelta se envió compensación
        self._pcmd_tuple = None
        self._vuelo_prueba = None      # segundos en el aire pedidos para un vuelo de prueba
        self._aterrizar_en = 0.0       # momento en que el vuelo de prueba debe aterrizar
        # mantener posición con la cámara
        self.control = None            # ControlPosicion mientras se corrige
        self.objetivo_despegue = None  # (x, y) donde estaba al ordenar el despegue
        self._mando = None             # (roll, pitch, momento) que debe enviar el hilo del dron
        self._pilotando = False        # si el hilo está enviando inclinaciones (PCMD flag 1)
        self._sin_etiqueta_desde = None
        self.sujecion_estado = None    # texto para la página: corrigiendo / sin etiqueta / esperando
        self._alejandose_desde = None  # desde cuándo se aleja de su sitio pese a la corrección
        self._en_aire_desde = None     # desde cuándo está en el aire (la corrección espera a que pase el tirón)
        self.prueba_activa = False     # "Prueba de respuesta" en curso: manda ella, no "Mantener posición"
        self.inclinacion_maxima = None # grados, según el propio Mambo al conectar

    # ---------------- estado ----------------
    def vuelo(self):
        if self.mambo is None or self.estado != "conectado":
            return None
        return self.mambo.sensors.flying_state

    def bateria(self):
        if self.mambo is None or self.estado != "conectado":
            return None
        return self.mambo.sensors.battery

    def en_vuelo(self):
        return self.vuelo() in FLYING

    def foto(self):
        return {
            "address": self.address,
            "name": self.name,
            "label": self.c.etiquetas.get(self.address, ""),
            "rssi": self.rssi,
            "estado": self.estado,
            "vuelo": self.vuelo(),
            "bateria": self.bateria(),
            "error": self.error,
            "etiqueta": self.c.numero_etiqueta(self.address),
            "pos": self.c.posicion_dron(self.address),
            "sujecion": self.foto_sujecion(),
            "prueba": ({k: self.c.ultima_prueba[self.address].get(k) for k in ("veredicto", "giro", "texto")}
                       if self.address in self.c.ultima_prueba else None),
            "inclinacion_maxima": self.inclinacion_maxima,
        }

    def foto_sujecion(self):
        c = self.control
        if not self.c.sujecion["activa"] or self.sujecion_estado is None:
            return None
        return {"estado": self.sujecion_estado,
                "objetivo": list(c.objetivo) if c else None,
                "desvio": round(c.desvio, 1) if c and c.desvio is not None else None,
                "mando": list(c.salida) if c else None}

    # ---------------- órdenes ----------------
    def encolar(self, nombre, funcion, urgente=False):
        with self._cv:
            if urgente:
                # lo urgente (aterrizar, cortar motores) va primero y anula despegues/giros pendientes
                self._ordenes.clear()
                self._ordenes.appendleft((nombre, funcion))
            else:
                self._ordenes.append((nombre, funcion))
            self._cv.notify()

    def _siguiente(self):
        with self._cv:
            return self._ordenes.popleft() if self._ordenes else None

    def _leer_ajustes_vuelo(self, nombre):
        """Pide al Mambo sus ajustes y apunta la inclinación máxima: con ella se interpreta un 20 % de orden."""
        try:
            t = self.mambo.command_parser.get_command_tuple("common", "Settings", "AllSettings")
            self.mambo.drone_connection.send_noparam_command_packet_ack(t)
            self.mambo.smart_sleep(1)
        except Exception:
            pass
        sd = dict(getattr(self.mambo.sensors, "sensors_dict", {}) or {})
        actual = sd.get("MaxTiltChanged_current")
        try:
            baja = actual is not None and float(actual) < INCLINACION_MAXIMA_DESEADA - 0.5
        except (TypeError, ValueError):
            baja = False
        if baja:
            # con 5° un 20 % de orden es solo 1° de inclinación: el dron casi no se mueve y no puede corregir
            try:
                self.mambo.set_max_tilt(INCLINACION_MAXIMA_DESEADA)
                self.mambo.smart_sleep(0.5)
                self.mambo.drone_connection.send_noparam_command_packet_ack(t)
                self.mambo.smart_sleep(1)
                sd = dict(getattr(self.mambo.sensors, "sensors_dict", {}) or {})
                self.c.log("info", "%s: inclinación máxima cambiada de %.0f° a %s°"
                           % (nombre, float(actual), sd.get("MaxTiltChanged_current", "?")))
                self.c.evento(self, "inclinacion_cambiada", "%s -> %s" % (actual, sd.get("MaxTiltChanged_current")))
                actual = sd.get("MaxTiltChanged_current", actual)
            except Exception as e:
                self.c.log("aviso", "%s: no se pudo cambiar la inclinación máxima (%s)" % (nombre, e))
        self.inclinacion_maxima = actual
        if actual is not None:
            self.c.log("info", "%s: inclinación máxima configurada %.0f° (admite de %s a %s°)"
                       % (nombre, float(actual), sd.get("MaxTiltChanged_min", "?"), sd.get("MaxTiltChanged_max", "?")))
            self.c.evento(self, "inclinacion_maxima", "%s (min %s, max %s)" % (actual, sd.get("MaxTiltChanged_min"),
                                                                                sd.get("MaxTiltChanged_max")))
        else:
            self.c.evento(self, "inclinacion_maxima", "no informada")

    # ---------------- ciclo de vida ----------------
    def conectar(self):
        if self._hilo is not None and self._hilo.is_alive():
            return
        self._parar = False
        self.error = None
        self.estado = "conectando"
        self._hilo = threading.Thread(target=self._bucle, name="dron-%s" % self.address, daemon=True)
        self._hilo.start()

    def desconectar(self):
        self._parar = True
        with self._cv:
            self._cv.notify()

    def _bucle(self):
        nombre = self.c.nombre(self.address)
        self.c.log("info", "%s: conectando..." % nombre)
        self.c.evento(self, "conectando")
        t_inicio = time.monotonic()
        ultimo_vuelo = None
        try:
            self.mambo = Mambo(self.address, use_wifi=False)

            def aviso_enlace(evento, detalle):
                self.c.evento(self, evento, detalle)
                if evento == "enlace_perdido":
                    self.c.log("aviso", "%s: se ha cortado el Bluetooth, reconectando..." % self.c.nombre(self.address))
                elif evento == "reconectado":
                    self.c.log("ok", "%s: Bluetooth reconectado (%s)" % (self.c.nombre(self.address), detalle))
            self.mambo.drone_connection.on_event = aviso_enlace
            if not self.mambo.connect(num_retries=3):
                motivo = getattr(self.mambo.drone_connection, "last_error", None) or "sin detalle"
                self.estado = "error"
                self.error = "No se pudo conectar: %s" % motivo
                self.c.log("error", "%s: no se pudo conectar (%s). ¿Está encendido y sin conectar al móvil?"
                           % (nombre, motivo))
                self.c.evento(self, "fallo_conexion", "%s (%.1f s)" % (motivo, time.monotonic() - t_inicio))
                return
            # no se da por conectado hasta tener su estado real (batería y si está en tierra)
            self.mambo.smart_sleep(1)
            self.mambo.ask_for_state_update()
            self.mambo.smart_sleep(1)
            self._leer_ajustes_vuelo(nombre)
            self.estado = "conectado"
            self.c.log("ok", "%s: conectado" % nombre)
            self.c.evento(self, "conectado", "%.1f s" % (time.monotonic() - t_inicio))

            ultima_vuelta = time.monotonic()
            while not self._parar:
                # mide si el hilo de este dron se queda bloqueado (Bluetooth saturado o lento)
                ahora = time.monotonic()
                if ahora - ultima_vuelta > 1.0:
                    self.c.evento(self, "retraso_ble", "%.2f s sin poder atender al dron" % (ahora - ultima_vuelta))
                    if ahora - ultima_vuelta > 2.0:
                        self.c.log("aviso", "%s: Bluetooth lento (%.1f s de retraso)" % (nombre, ahora - ultima_vuelta))
                ultima_vuelta = ahora
                orden = self._siguiente()
                if orden is not None:
                    titulo, funcion = orden
                    try:
                        funcion()
                    except Exception as e:
                        self.c.log("error", "%s: fallo en '%s': %s" % (nombre, titulo, e))
                    continue

                self._servicio_aterrizaje()
                self._servicio_sujecion()
                self._servicio_mantener_enlace()
                self.mambo.smart_sleep(0.05 if self._pilotando else 0.1)

                vuelo = self.vuelo()
                if vuelo != ultimo_vuelo:
                    if ultimo_vuelo is not None:
                        self.c.evento(self, "estado", "%s -> %s" % (ultimo_vuelo, vuelo))
                    # de 'en el aire' a 'en tierra' sin pasar por 'aterrizando': se ha caído
                    if ultimo_vuelo in ("takingoff", "hovering", "flying") and vuelo == "landed":
                        self.cancelar_vuelo_prueba()
                        self._aterrizar_hasta = 0.0
                        self.c.evento(self, "caida", "de %s a landed sin aterrizar" % ultimo_vuelo)
                        self.c.log("error", "%s: ¡CAÍDA! Ha pasado de en el aire a en tierra sin aterrizar. "
                                            "Revisa hélices y motores antes de volver a volar." % nombre)
                    ultimo_vuelo = vuelo
                    # el vuelo de prueba cuenta desde que el dron está de verdad en el aire
                    if vuelo == "hovering" and self._vuelo_prueba:
                        self._aterrizar_en = time.monotonic() + self._vuelo_prueba
                        self._vuelo_prueba = None
                if self._aterrizar_en and time.monotonic() >= self._aterrizar_en:
                    self._aterrizar_en = 0.0
                    self.c.log("info", "%s: fin del vuelo de prueba" % nombre)
                    self.c.evento(self, "fin_vuelo_prueba")
                    self._aterrizar()

                conn = self.mambo.drone_connection
                if not conn.is_connected() and not conn._closing:
                    self.c.log("aviso", "%s: enlace perdido, reintentando..." % nombre)
                    self.c.evento(self, "enlace_perdido")
                    if not conn._reconnect(3):
                        self.estado = "error"
                        self.error = "Enlace perdido"
                        self.c.log("error", "%s: enlace perdido definitivamente" % nombre)
                        return
                    self.c.log("ok", "%s: reconectado" % nombre)
                    self.c.evento(self, "reconectado")

            if self.en_vuelo():
                self.c.log("aviso", "%s: estaba en vuelo, aterrizando antes de desconectar" % nombre)
                self.mambo.land()
                self.mambo.safe_land(6)
        except Exception as e:
            self.estado = "error"
            self.error = str(e)
            self.c.log("error", "%s: %s" % (nombre, e))
            self.c.evento(self, "error", str(e))
        finally:
            try:
                if self.mambo is not None:
                    self.mambo.disconnect()
            except Exception:
                pass
            if self.estado != "error":
                self.estado = "desconectado"
                self.c.log("info", "%s: desconectado" % nombre)
            self.c.evento(self, "desconectado")

    # ---------------- acciones de vuelo (se ejecutan en el hilo del dron) ----------------
    def _despegar(self):
        if self.vuelo() != "landed":
            return
        self.c.log("info", "%s: despegando" % self.c.nombre(self.address))
        t0 = time.monotonic()
        ok = self.mambo.takeoff()
        tardo = time.monotonic() - t0
        if not ok:
            self.c.log("aviso", "%s: el dron no confirmó el despegue" % self.c.nombre(self.address))
        if not ok or tardo > 1.0:
            # el dron confirma en ~0,1 s; más tiempo significa paquetes perdidos y reintentos por Bluetooth
            self.c.evento(self, "despegue_lento", "confirmado=%s en %.2f s" % (ok, tardo))

    def programar_vuelo_prueba(self, segundos):
        self._vuelo_prueba = float(segundos)
        # por si nunca llega a "en el aire": aterriza igualmente pasado un margen
        self._aterrizar_en = time.monotonic() + 10 + float(segundos)

    def cancelar_vuelo_prueba(self):
        self._vuelo_prueba = None
        self._aterrizar_en = 0.0

    def _aterrizar(self):
        self._aterrizar_hasta = time.monotonic() + 8
        self._ultimo_aterrizar = time.monotonic()
        self.mambo.land()

    def _servicio_aterrizaje(self):
        # reintenta aterrizar cada segundo hasta que el dron diga que aterriza o está en tierra
        ahora = time.monotonic()
        if ahora > self._aterrizar_hasta:
            return
        if self.vuelo() in ("landing", "landed", "emergency"):
            self._aterrizar_hasta = 0.0
            return
        if ahora - self._ultimo_aterrizar > 1.0:
            self._ultimo_aterrizar = ahora
            self.mambo.land()

    def _calibrar(self):
        if self.vuelo() != "landed":
            return
        self.mambo.flat_trim()
        self.c.log("ok", "%s: calibrado (flat trim)" % self.c.nombre(self.address))

    def _tupla_pcmd(self):
        if self._pcmd_tuple is None:
            self._pcmd_tuple = self.mambo.command_parser.get_command_tuple("minidrone", "Piloting", "PCMD")
        return self._pcmd_tuple

    def _servicio_mantener_enlace(self):
        """Cada 0,5 s, un PCMD 'sin pilotaje' (no mueve el dron) para que el Bluetooth no se corte por inactividad."""
        ahora = time.monotonic()
        if ahora - getattr(self, "_ultimo_keepalive", 0.0) < 0.5:
            return
        self._ultimo_keepalive = ahora
        try:
            self.mambo.drone_connection.send_pcmd_idle(self._tupla_pcmd())
        except Exception:
            pass

    def _servicio_sujecion(self):
        """
        Envía la inclinación que calcula el control de posición (unas 20 veces por segundo).
        Solo con el dron en el aire, sin orden de aterrizar y con un mando reciente (< 0,3 s):
        si la cámara deja de dar posiciones, se deja de pilotar y el Mambo vuelve a pilotarse solo.
        """
        m = self._mando
        ahora = time.monotonic()
        activo = (m is not None and ahora - m[2] < 0.3 and self.vuelo() in ("hovering", "flying")
                  and ahora > self._aterrizar_hasta)
        if activo:
            self.mambo.fly_direct(roll=m[0], pitch=m[1], yaw=0, vertical_movement=0)
            self._pilotando = True
            self._ultimo_keepalive = ahora
        elif self._pilotando:
            # deja de pilotar: un PCMD 'sin pilotaje' devuelve el control al propio Mambo
            self._pilotando = False
            try:
                self.mambo.drone_connection.send_pcmd_idle(self._tupla_pcmd())
            except Exception:
                pass

    def _servicio_compensacion(self):
        """
        DESACTIVADO: mandar pilotaje manual (PCMD con flag 1) hace que el Mambo deje de usar su propia
        estabilización por cámara, así que en vez de corregir el desplazamiento lo empeora.
        Se deja el código por si sirve con otro tipo de dron; no se llama desde el bucle.
        """
        """
        Mientras el dron está quieto en el aire, le manda un pequeño empuje fijo (como el 'trim' de un
        mando de radiocontrol) para contrarrestar su tendencia a desplazarse. Nunca durante el despegue,
        el aterrizaje o una orden de aterrizar.
        """
        comp = self.c.compensacion(self.address)
        adelante, lateral = comp["adelante"], comp["lateral"]
        activo = (self.vuelo() in ("hovering", "flying") and time.monotonic() > self._aterrizar_hasta
                  and (adelante or lateral))
        if activo:
            self.mambo.fly_direct(roll=lateral, pitch=adelante, yaw=0, vertical_movement=0)
            self._compensando = True
        elif self._compensando:
            # deja de empujar: un último mensaje a cero
            if self.vuelo() in ("hovering", "flying"):
                self.mambo.fly_direct(roll=0, pitch=0, yaw=0, vertical_movement=0)
            self._compensando = False

    def _cortar_motores(self):
        self._aterrizar_hasta = 0.0
        self.mambo.emergency()

    def _girar(self, grados):
        if self.en_vuelo():
            self.mambo.turn_degrees(grados)



def analizar_respuesta(muestras, fuerza_pct=30, duracion=1.0):
    """
    Analiza la "Prueba de respuesta": empujones hacia delante, atrás, derecha e izquierda, cada uno de
    `duracion` s, con pausas. Para cada empujón compara la velocidad justo antes (cuando aún no ha hecho
    efecto) con la del final (cuando ya ha hecho efecto, contando ~0,3-0,4 s de retraso):
        cambio de velocidad = respuesta a la orden, ya sin la deriva que traía.
    Con su dirección (respecto a la flecha del dron) se sabe si cada eje responde bien, al revés o girado, y
    si los dos ejes coinciden (giro de la etiqueta) o no (un eje invertido = espejo).
    """
    import numpy as np
    # fuera fotogramas repetidos (vídeo congelado): misma posición exacta que el anterior
    m = []
    for s_ in muestras:
        if m and s_[2] == m[-1][2] and s_[3] == m[-1][3]:
            continue
        m.append(s_)
    if len(m) < 20:
        return None
    t = np.array([s_[0] for s_ in m])
    px = np.array([s_[2] for s_ in m]); py = np.array([s_[3] for s_ in m])

    def velocidad(t0, t1):
        w = (t >= t0) & (t <= t1)
        if w.sum() < 4:
            return None
        return np.polyfit(t[w], px[w], 1)[0], np.polyfit(t[w], py[w], 1)[0]

    def cambio(fase):
        idx = [i for i, s_ in enumerate(m) if s_[1] == fase]
        if not idx:
            return None
        ti = m[idx[0]][0]
        rumbo = float(np.median([m[i][4] for i in idx]))
        antes = velocidad(ti - 0.5, ti + 0.15)
        despues = velocidad(ti + duracion - 0.2, ti + duracion + 0.6)
        if antes is None or despues is None:
            return None
        return despues[0] - antes[0], despues[1] - antes[1], rumbo

    resultados = {}
    for fase, contraria, ang_orden in (("delante", "atras", 0.0), ("derecha", "izquierda", 90.0)):
        a_, b_ = cambio(fase), cambio(contraria)
        if a_ is not None and b_ is not None:
            # (respuesta + deriva) - (-respuesta + deriva) = 2 * respuesta
            dvx, dvy, rumbo = (a_[0] - b_[0]) / 2, (a_[1] - b_[1]) / 2, (a_[2] + b_[2]) / 2
        elif a_ is not None:
            dvx, dvy, rumbo = a_
        elif b_ is not None:
            dvx, dvy, rumbo = -b_[0], -b_[1], b_[2]
        else:
            continue
        modulo = math.hypot(dvx, dvy)
        # dirección del cambio en el sistema del rumbo (0 = hacia su flecha, sentido horario)
        ang = math.degrees(math.atan2(dvx, dvy)) - rumbo
        desvio = ((ang - ang_orden) + 180) % 360 - 180
        resultados[fase] = {"cambio": modulo, "desvio": desvio}

    if not resultados:
        return None
    partes = []
    for fase, r_ in resultados.items():
        partes.append("%s: cambio de %.0f cm/s, %+.0f° respecto a lo ordenado" % (fase, r_["cambio"], r_["desvio"]))
    detalle = "; ".join(partes)
    cambios = [r_["cambio"] for r_ in resultados.values()]
    fuerza = float(np.mean(cambios)) / (fuerza_pct * duracion)      # cm/s² por cada %
    if max(cambios) < 8:
        return {"veredicto": "sin_efecto", "giro": None, "fuerza": fuerza, "detalle": detalle,
                "texto": "casi no responde: cambios de velocidad de %.0f cm/s o menos (%s)" % (max(cambios), detalle)}
    if len(resultados) < 2:
        r_ = list(resultados.values())[0]
        return {"veredicto": "incompleta", "giro": r_["desvio"], "fuerza": fuerza, "detalle": detalle,
                "texto": "solo se pudo medir un eje (%s)" % detalle}
    a, b = resultados["delante"]["desvio"], resultados["derecha"]["desvio"]
    dif = ((a - b) + 180) % 360 - 180
    if abs(dif) > 60:
        return {"veredicto": "espejo", "giro": None, "fuerza": fuerza, "detalle": detalle,
                "texto": "los dos ejes NO responden igual (%+.0f° y %+.0f°): uno va al revés que el otro (%s)" % (a, b, detalle)}
    giro = math.degrees(math.atan2((math.sin(math.radians(a)) + math.sin(math.radians(b))) / 2,
                                   (math.cos(math.radians(a)) + math.cos(math.radians(b))) / 2))
    if abs(giro) <= 30:
        ver, txt = "bien", "responde BIEN: hacia donde apunta su flecha (%+.0f°)" % giro
    elif abs(giro) >= 150:
        ver, txt = "al_reves", "responde AL REVÉS: hacia el lado contrario a su flecha (%+.0f°)" % giro
    else:
        ver, txt = "girado", "responde GIRADO %+.0f° respecto a su flecha" % giro
    return {"veredicto": ver, "giro": giro, "fuerza": fuerza, "detalle": detalle,
            "texto": "%s; fuerza %.2f cm/s² por %% (%s)" % (txt, fuerza, detalle)}

class Controlador:
    def __init__(self, bateria_minima=20, archivo_etiquetas="drones.json", simulado=False):
        self.bateria_minima = bateria_minima
        self.simulado = simulado
        self.drones = collections.OrderedDict()
        self.buscando = False
        self._log = collections.deque(maxlen=300)
        self._log_id = 0
        self._log_lock = threading.Lock()
        self.archivo_etiquetas = archivo_etiquetas
        self.etiquetas = self._cargar_etiquetas()
        self.archivo_compensaciones = "compensaciones_simuladas.json" if simulado else "compensaciones.json"
        self.compensaciones = self._cargar_json(self.archivo_compensaciones)
        self.ultimo_contacto = time.monotonic()
        self.arranque = "%x" % int(time.time() * 1000)   # cambia en cada arranque del panel
        self.paginas = {}              # id de cada pestaña del panel -> última vez que preguntó
        self._temporizadores = []
        self.registro = Registro("registros_simulados" if simulado else "registros")
        self.camara = None                  # se crea al iniciar la cámara (requiere OpenCV)
        self._ultimo_registro_pos = 0.0
        self.sujecion = {"activa": False, "fuerza": 1.0}
        self.ultima_prueba = {}                 # address -> resultado de la última "Prueba de respuesta"
        threading.Thread(target=self._vigilancia, name="vigilancia", daemon=True).start()
        threading.Thread(target=self._bucle_sujecion, name="sujecion", daemon=True).start()
        self.log("info", "Panel iniciado en modo %s" % ("SIMULADO" if simulado else "REAL (Bluetooth)"))

    # ---------------- utilidades ----------------
    def log(self, nivel, texto):
        with self._log_lock:
            self._log_id += 1
            self._log.append({"id": self._log_id, "t": time.strftime("%H:%M:%S"), "nivel": nivel, "texto": texto})

    def evento(self, dron, evento, detalle=""):
        """Una fila en el CSV de la sesión (dron puede ser None para sucesos generales)."""
        if dron is None:
            self.registro.evento("", "", evento, detalle)
        else:
            self.registro.evento(self.nombre(dron.address), dron.address, evento, detalle,
                                 dron.bateria(), dron.vuelo())
        if self.registro.ruta and not getattr(self, "_ruta_avisada", False):
            self._ruta_avisada = True
            self.log("info", "Registro de esta sesión: %s" % os.path.abspath(self.registro.ruta))

    def log_desde(self, ultimo_id):
        with self._log_lock:
            return [e for e in self._log if e["id"] > ultimo_id]

    def nombre(self, address):
        return self.etiquetas.get(address) or (self.drones[address].name if address in self.drones else address)

    def _cargar_etiquetas(self):
        try:
            with open(self.archivo_etiquetas, encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}

    @staticmethod
    def _cargar_json(ruta):
        try:
            with open(ruta, encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}

    LIMITE_COMPENSACION = 25

    def compensacion(self, address):
        c = self.compensaciones.get(address) or {}
        return {"adelante": int(c.get("adelante", 0)), "lateral": int(c.get("lateral", 0))}

    def ajustar_compensacion(self, address, eje, delta=None, valor=None):
        """eje: 'adelante' (+ hacia delante) o 'lateral' (+ hacia la derecha). En % de la inclinación máxima."""
        if address not in self.drones or eje not in ("adelante", "lateral"):
            return {"ok": False, "error": "Dron o eje no válido"}
        c = self.compensacion(address)
        nuevo = int(valor) if valor is not None else c[eje] + int(delta or 0)
        nuevo = max(-self.LIMITE_COMPENSACION, min(self.LIMITE_COMPENSACION, nuevo))
        c[eje] = nuevo
        self.compensaciones[address] = c
        try:
            with open(self.archivo_compensaciones, "w", encoding="utf-8") as f:
                json.dump(self.compensaciones, f, indent=2)
        except Exception as e:
            self.log("aviso", "No se pudo guardar la compensación: %s" % e)
        d = self.drones[address]
        self.evento(d, "compensacion", "adelante=%d lateral=%d" % (c["adelante"], c["lateral"]))
        self.log("info", "%s: compensación adelante %+d, lateral %+d" % (self.nombre(address), c["adelante"], c["lateral"]))
        return {"ok": True, "comp": c}

    def poner_etiqueta(self, address, etiqueta):
        etiqueta = (etiqueta or "").strip()[:30]
        if etiqueta:
            self.etiquetas[address] = etiqueta
        else:
            self.etiquetas.pop(address, None)
        try:
            with open(self.archivo_etiquetas, "w", encoding="utf-8") as f:
                json.dump(self.etiquetas, f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.log("aviso", "No se pudieron guardar los nombres: %s" % e)
        return {"ok": True}

    def paginas_activas(self, segundos=3.0):
        ahora = time.monotonic()
        return sum(1 for t in list(self.paginas.values()) if ahora - t <= segundos)

    # ---------------- cámara (fase 3) ----------------
    def numero_etiqueta(self, address):
        """El número de etiqueta sale del nombre del dron: 'Dron 3' lleva la etiqueta 3."""
        m = re.search(r"\d+", self.etiquetas.get(address, ""))
        return int(m.group()) if m else None

    def posicion_dron(self, address):
        n = self.numero_etiqueta(address)
        if n is None or self.camara is None or not self.camara.activa:
            return None
        return self.camara.posicion(n)

    def _al_detectar(self, etiquetas):
        # las etiquetas de los drones van más altas que el suelo (sobre el dron): no sirven para nivelar la cámara
        if self.camara is not None:
            self.camara.ids_excluir_nivel = {self.numero_etiqueta(a) for a in list(self.drones)} - {None}
        # cada 0,5 s, la posición de cada etiqueta vista queda en el registro (para medir desplazamientos)
        ahora = time.monotonic()
        if ahora - self._ultimo_registro_pos < 0.5:
            return
        self._ultimo_registro_pos = ahora
        por_numero = {self.numero_etiqueta(a): d for a, d in list(self.drones.items())}
        for e in etiquetas:
            d = por_numero.get(e["id"])
            detalle = "x=%.1f y=%.1f rumbo=%.0f" % (e["x"], e["y"], e["rumbo"])
            if d is not None:
                self.registro.evento(self.nombre(d.address), d.address, "posicion", detalle, d.bateria(), d.vuelo())
            else:
                self.registro.evento("etiqueta %d" % e["id"], "", "posicion", detalle)

    def _crear_camara(self):
        if self.camara is None:
            from pyparrot.panel.vision import Camara
            self.camara = Camara(al_detectar=self._al_detectar)
            self._aplicar_ajustes_camara()
        return self.camara

    # ---- ajustes de las etiquetas: tamaño impreso y cómo está girada cada una en su dron ----
    def _ruta_ajustes_camara(self):
        carpeta = os.path.dirname(os.path.abspath(self.archivo_etiquetas))
        return os.path.join(carpeta, "camara_simulada.json" if self.simulado else "camara.json")

    def _leer_ajustes_camara(self):
        ajustes = {"lado_cm": 5.0, "giros": {}}
        try:
            with open(self._ruta_ajustes_camara(), encoding="utf-8") as f:
                datos = json.load(f)
            ajustes["lado_cm"] = float(datos.get("lado_cm", 5.0))
            ajustes["giros"] = {str(k): float(v) for k, v in (datos.get("giros") or {}).items()}
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        return ajustes

    def _guardar_ajustes_camara(self, ajustes):
        with open(self._ruta_ajustes_camara(), "w", encoding="utf-8") as f:
            json.dump(ajustes, f, ensure_ascii=False, indent=1)

    def _aplicar_ajustes_camara(self):
        a = self._leer_ajustes_camara()
        if self.camara is not None:
            self.camara.lado_cm = a["lado_cm"]
            self.camara.giros = {int(k): v for k, v in a["giros"].items()}
        return a

    def camara_ajustes(self, lado_cm):
        try:
            lado = float(lado_cm)
        except (TypeError, ValueError):
            return {"ok": False, "error": "Tamaño de etiqueta no válido"}
        if not 2.0 <= lado <= 15.0:
            return {"ok": False, "error": "El tamaño de la etiqueta debe estar entre 2 y 15 cm"}
        a = self._leer_ajustes_camara()
        a["lado_cm"] = lado
        self._guardar_ajustes_camara(a)
        self._aplicar_ajustes_camara()
        self.log("info", "Etiquetas de %s cm: las distancias se calculan con ese tamaño" % ("%g" % lado).replace(".", ","))
        self.evento(None, "etiqueta_lado", str(lado))
        return {"ok": True}

    def fijar_orientacion(self):
        """Con los drones en el suelo y el morro hacia arriba de la imagen: aprende cómo está girada cada etiqueta."""
        cam = self.camara
        if cam is None or not cam.activa:
            return {"ok": False, "error": "Inicia la cámara antes de fijar la orientación"}
        if any(d.en_vuelo() for d in self.drones.values()):
            return {"ok": False, "error": "Aterriza todos los drones antes de fijar la orientación"}
        ahora = time.monotonic()
        vistas = [e for e in list(cam.etiquetas.values()) if ahora - e["visto"] < 0.5]
        if not vistas:
            return {"ok": False, "error": "La cámara no ve ninguna etiqueta ahora mismo"}
        a = self._leer_ajustes_camara()
        nombres = {}
        for d in self.drones.values():
            n = self.numero_etiqueta(d.address)
            if n is not None:
                nombres[n] = self.nombre(d.address)
        for e in sorted(vistas, key=lambda e: e["id"]):
            crudo = e.get("rumbo_crudo", e["rumbo"])
            giro = round(((crudo + 180.0) % 360.0) - 180.0, 1)     # de -180 a 180
            a["giros"][str(e["id"])] = giro
            quien = nombres.get(e["id"], "Etiqueta %d" % e["id"])
            self.log("ok", "%s: etiqueta girada %s° respecto al morro; corregido" % (quien, ("%.0f" % giro)))
        self._guardar_ajustes_camara(a)
        self._aplicar_ajustes_camara()
        self.evento(None, "orientacion", " ".join("%s=%s" % kv for kv in sorted(a["giros"].items())))
        return {"ok": True, "giros": a["giros"]}

    def camara_fuentes(self):
        try:
            from pyparrot.panel.vision import buscar_camaras
        except ImportError as e:
            return {"ok": False, "error": "Falta OpenCV: vuelve a ejecutar 0_instalar.bat (%s)" % e}
        if self.camara is not None and self.camara.activa:
            return {"ok": False, "error": "Detén la cámara antes de buscar otras"}
        fuentes = [{"valor": str(c["indice"]), "texto": "Cámara %d (%s)" % (c["indice"], c["resolucion"])}
                   for c in buscar_camaras()]
        if self.simulado:
            fuentes.insert(0, {"valor": "sim", "texto": "Cámara simulada"})
        self.log("info", "Cámaras encontradas: %s" % (", ".join(f["texto"] for f in fuentes) or "ninguna"))
        return {"ok": True, "fuentes": fuentes}

    def camara_iniciar(self, fuente):
        try:
            cam = self._crear_camara()
        except ImportError as e:
            return {"ok": False, "error": "Falta OpenCV: vuelve a ejecutar 0_instalar.bat (%s)" % e}
        if fuente in (None, ""):
            return {"ok": False, "error": "Elige una cámara"}
        cam.iniciar(str(fuente))
        self.log("info", "Iniciando cámara %s" % fuente)
        self.evento(None, "camara_iniciar", str(fuente))
        return {"ok": True}

    def camara_detener(self):
        if self.camara is not None:
            self.camara.detener()
            self.log("info", "Cámara detenida")
            self.evento(None, "camara_detener")
        return {"ok": True}

    def camara_foto(self):
        if self.camara is None or not self.camara.activa:
            return {"ok": False, "error": "Inicia la cámara antes de guardar una foto"}
        carpeta = "registros_simulados" if self.simulado else "registros"
        os.makedirs(carpeta, exist_ok=True)
        ruta = os.path.join(carpeta, "foto_camara_%s.png" % time.strftime("%Y-%m-%d_%H-%M-%S"))
        if not self.camara.guardar_foto(ruta):
            return {"ok": False, "error": "Todavía no hay imagen de la cámara"}
        n = len([e for e in self.camara.estado().get("etiquetas", []) if e.get("edad", 9) < 0.5])
        self.log("ok", "Foto guardada (%d etiquetas visibles): %s" % (n, os.path.abspath(ruta)))
        self.evento(None, "camara_foto", ruta)
        return {"ok": True, "ruta": os.path.abspath(ruta)}

    def estado_camara(self):
        if self.camara is None:
            return {"activa": False}
        # nombres de los drones para dibujarlos en el vídeo
        self.camara.nombres = {self.numero_etiqueta(a): self.nombre(a) for a in list(self.drones)
                               if self.numero_etiqueta(a) is not None}
        return self.camara.estado()

    def estado(self, pagina=None):
        ahora = time.monotonic()
        self.ultimo_contacto = ahora
        if pagina:
            self.paginas[pagina] = ahora
            for k, t in list(self.paginas.items()):
                if ahora - t > 30:
                    self.paginas.pop(k, None)
        return {
            "camara": self.estado_camara(),
            "arranque": self.arranque,
            "pestanas": self.paginas_activas(),
            "simulado": self.simulado,
            "buscando": self.buscando,
            "bateria_minima": self.bateria_minima,
            "sujecion": dict(self.sujecion),
            "drones": [d.foto() for d in self.drones.values()],
        }

    def _sel(self, addresses):
        return [self.drones[a] for a in addresses if a in self.drones]

    # ---------------- búsqueda ----------------
    def buscar(self, segundos=8):
        if self.buscando:
            return {"ok": False, "error": "Ya se está buscando"}
        self.buscando = True
        threading.Thread(target=self._buscar, args=(segundos,), daemon=True).start()
        return {"ok": True}

    def _buscar(self, segundos):
        self.log("info", "Buscando drones durante %d s..." % segundos)
        try:
            encontrados = blec._BleakLoop.run(
                blec.BleakScanner.discover(timeout=segundos, return_adv=True), timeout=segundos + 15)
            n = 0
            otros_parrot = []
            todos = []
            for device, adv in encontrados.values():
                nombre = adv.local_name or getattr(device, "name", None) or ""
                todos.append((adv.rssi, device.address, nombre))
                es_parrot = device.address.upper().startswith(PARROT_PREFIJOS)
                if not any(m in nombre for m in MINIDRONE_NAMES):
                    if not es_parrot:
                        continue
                    # un Mambo al que le cambiaron el nombre (p. ej. desde la app del móvil)
                    otros_parrot.append("%s (%s)" % (nombre or "sin nombre", device.address))
                n += 1
                d = self.drones.get(device.address)
                if d is None:
                    d = Dron(device.address, nombre, self)
                    self.drones[device.address] = d
                d.name = nombre
                d.rssi = adv.rssi
            # diagnóstico: todo lo que se ha visto queda en el CSV de la sesión
            for rssi, addr, nombre in sorted(todos, reverse=True):
                self.registro.evento(nombre, addr, "visto_ble", "%s dBm" % rssi)
            conectados = [self.nombre(d.address) for d in list(self.drones.values()) if d.estado == "conectado"]
            self.evento(None, "busqueda", "%d drones nuevos, %d dispositivos BLE en total, ya conectados: %s"
                        % (n, len(todos), ", ".join(conectados) or "ninguno"))
            if otros_parrot:
                self.log("info", "Dron Parrot con nombre cambiado, añadido igualmente: %s" % "; ".join(otros_parrot))
            self._registrar_emparejados()
            if n:
                self.log("ok", "Encontrados %d drones (%d dispositivos Bluetooth en total)" % (n, len(todos)))
            else:
                self.log("aviso", "No se ha encontrado ningún Mambo nuevo (%d dispositivos Bluetooth en total). "
                         "Los que ya están conectados no aparecen en la búsqueda." % len(todos))
        except Exception as e:
            self.log("error", "Error al buscar: %s. ¿Está el Bluetooth activado?" % e)
        finally:
            self.buscando = False

    def _registrar_emparejados(self):
        """En Windows, anota los dispositivos Bluetooth LE emparejados: un Mambo emparejado puede no anunciarse."""
        import sys
        if sys.platform != "win32" or self.simulado:
            return
        try:
            from winrt.windows.devices.bluetooth import BluetoothLEDevice
            from winrt.windows.devices.enumeration import DeviceInformation

            async def listar():
                sel = BluetoothLEDevice.get_device_selector_from_pairing_state(True)
                buscar = getattr(DeviceInformation, "find_all_async_aqs_filter", None) or DeviceInformation.find_all_async
                return [d.name for d in await buscar(sel)]

            nombres = blec._BleakLoop.run(listar(), timeout=10)
            self.registro.evento("", "", "emparejados_windows", ", ".join(nombres) or "ninguno")
            parrot = [x for x in nombres if any(m in (x or "") for m in MINIDRONE_NAMES)]
            if parrot:
                self.log("aviso", "Windows tiene emparejado: %s. Quítalo en Configuración → Bluetooth y dispositivos"
                         % ", ".join(parrot))
        except Exception as e:
            self.registro.evento("", "", "emparejados_windows", "no se pudo listar: %s" % e)

    # ---------------- conexión ----------------
    def conectar(self, addresses):
        for d in self._sel(addresses):
            if d.estado in ("desconectado", "error"):
                d.conectar()
        return {"ok": True}

    def desconectar(self, addresses):
        for d in self._sel(addresses):
            d.desconectar()
        return {"ok": True}

    # ---------------- vuelo ----------------
    def comprobar_despegue(self, addresses):
        problemas = []
        sel = self._sel(addresses)
        if not sel:
            problemas.append("No hay ningún dron seleccionado")
        for d in sel:
            n = self.nombre(d.address)
            if d.estado != "conectado":
                problemas.append("%s no está conectado" % n)
            elif d.vuelo() != "landed":
                problemas.append("%s no está en tierra (%s)" % (n, ESTADOS_ES.get(d.vuelo(), d.vuelo())))
            elif d.bateria() is not None and d.bateria() < self.bateria_minima:
                problemas.append("%s tiene %d%% de batería (mínimo %d%%)" % (n, d.bateria(), self.bateria_minima))
        return problemas

    def despegar(self, addresses, segundos=None):
        problemas = self.comprobar_despegue(addresses)
        if problemas:
            for p in problemas:
                self.log("error", "No se despega: %s" % p)
            return {"ok": False, "error": "; ".join(problemas)}
        sel = self._sel(addresses)
        # con "mantener posición", el sitio de cada dron es donde está ahora en el suelo
        for d in sel:
            d.control = None
            d.objetivo_despegue = None
            if self.sujecion["activa"]:
                p = self.posicion_dron(d.address)
                if p is not None:
                    d.objetivo_despegue = (p["x"], p["y"])
        self.evento(None, "orden_despegue", "%d drones%s" % (len(sel), ", vuelo de prueba %s s" % segundos if segundos else ""))
        for d in sel:
            self.evento(d, "orden_despegue")
            d.encolar("despegar", d._despegar)
        self.log("ok", "Despegue ordenado a %d drones" % len(sel))
        if segundos:
            for d in sel:
                d.programar_vuelo_prueba(segundos)
            self.log("info", "Vuelo de prueba: cada dron aterriza solo %d s después de quedarse en el aire"
                     % int(float(segundos)))
        return {"ok": True}

    def _fin_vuelo_prueba(self, addresses):
        self.log("info", "Fin del vuelo de prueba")
        self.aterrizar(addresses)

    def _cancelar_temporizadores(self):
        for t in self._temporizadores:
            t.cancel()
        self._temporizadores = []

    def aterrizar(self, addresses=None):
        sel = self._sel(addresses) if addresses else list(self.drones.values())
        n = 0
        for d in sel:
            d.cancelar_vuelo_prueba()
            if d.estado == "conectado":
                self.evento(d, "orden_aterrizaje", "todos" if addresses is None else "")
                d.encolar("aterrizar", d._aterrizar, urgente=True)
                n += 1
        if addresses is None:
            self._cancelar_temporizadores()
            self.log("aviso", "ATERRIZAR TODOS (%d drones)" % n)
        else:
            self.log("info", "Aterrizaje ordenado a %d drones" % n)
        return {"ok": True}

    def cortar_motores(self):
        self._cancelar_temporizadores()
        n = 0
        for d in self.drones.values():
            d.cancelar_vuelo_prueba()
            if d.estado == "conectado":
                self.evento(d, "orden_corte_motores")
                d.encolar("cortar motores", d._cortar_motores, urgente=True)
                n += 1
        self.log("error", "CORTE DE MOTORES en %d drones" % n)
        return {"ok": True}

    def calibrar(self, addresses):
        """Flat trim: el dron toma como 'horizontal' su posición actual. Solo en tierra y en superficie plana."""
        sel = [d for d in self._sel(addresses) if d.estado == "conectado" and d.vuelo() == "landed"]
        for d in sel:
            self.evento(d, "calibrar")
            d.encolar("calibrar", d._calibrar)
        if not sel:
            return {"ok": False, "error": "Solo se pueden calibrar drones conectados y en tierra"}
        self.log("info", "Calibración ordenada a %d drones" % len(sel))
        return {"ok": True}

    def girar(self, addresses, grados):
        grados = max(-180, min(180, int(grados)))
        sel = [d for d in self._sel(addresses) if d.en_vuelo()]
        for d in sel:
            self.evento(d, "orden_giro", "%d grados" % grados)
            d.encolar("girar", lambda d=d: d._girar(grados))
        self.log("info", "Giro de %d° ordenado a %d drones en vuelo" % (grados, len(sel)))
        return {"ok": True}

    # ---------------- mantener posición con la cámara (fase 3, parte 3) ----------------
    SUJECION_HZ = 20
    SUJECION_MAX_EDAD = 0.5      # s: una posición más vieja no sirve para corregir
    # s sin ver la etiqueta en el aire -> aterriza. Provisional (hito 3.3, no validado en vuelo): menos tiempo
    # a ciegas = menos recorrido fuera de la imagen (deriva medida de 5-30 cm/s)
    SUJECION_PERDIDA_ATERRIZA = 1.5
    # cm lejos de su sitio -> aterriza. Provisional (hito 3.3, no validado en vuelo): a la altura de vuelo la
    # cámara ve unos ±50 cm en el eje corto, así que el límite debe saltar antes de que el dron salga de la imagen
    SUJECION_MAX_DESVIO = 40.0
    SUJECION_ALEJA_DESVIO = 15.0      # cm: a partir de aquí se vigila si la corrección lo está alejando
    SUJECION_ALEJA_VEL = 5.0          # cm/s alejándose de su sitio
    SUJECION_ALEJA_TIEMPO = 1.0       # s seguidos alejándose -> la corrección empuja al revés: aterriza
    SUJECION_ESPERA_DESPEGUE = 3.0    # s tras quedarse en el aire sin corregir: el Mambo da un tirón de ~2,5 s al despegar
    FUERZAS = {0.6: "suave", 1.0: "normal", 1.4: "fuerte"}

    def poner_sujecion(self, activa=None, fuerza=None):
        if fuerza is not None:
            fuerza = float(fuerza)
            if fuerza not in self.FUERZAS:
                return {"ok": False, "error": "Fuerza no válida"}
            self.sujecion["fuerza"] = fuerza
            for d in list(self.drones.values()):
                if d.control is not None:
                    d.control.fuerza = fuerza
        if activa is not None:
            activa = bool(activa)
            if activa and (self.camara is None or not self.camara.activa):
                return {"ok": False, "error": "Inicia la cámara antes de activar «Mantener posición»"}
            if activa != self.sujecion["activa"]:
                self.sujecion["activa"] = activa
                for d in list(self.drones.values()):
                    d.control = None
                    d._mando = None
                    d.sujecion_estado = None
                    d._sin_etiqueta_desde = None
                    if d.en_vuelo():
                        d.objetivo_despegue = None     # en el aire: su sitio es donde está ahora
                if activa:
                    self.log("ok", "Mantener posición ACTIVADO (fuerza %s): cada dron en el aire se queda donde "
                                   "está, y los que despeguen, donde estaban en el suelo" % self.FUERZAS[self.sujecion["fuerza"]])
                else:
                    self.log("info", "Mantener posición desactivado: los Mambo vuelven a pilotarse solos")
        self.evento(None, "sujecion", "activa=%s fuerza=%s" % (self.sujecion["activa"], self.sujecion["fuerza"]))
        return {"ok": True, "sujecion": dict(self.sujecion)}

    def _bucle_sujecion(self):
        periodo = 1.0 / self.SUJECION_HZ
        ultimo_reg = {}
        while True:
            time.sleep(periodo)
            try:
                self._paso_sujecion(ultimo_reg)
            except Exception as e:
                # como la vigilancia: no puede morir; si falla, se deja de corregir y se avisa
                for d in list(self.drones.values()):
                    d._mando = None
                self.log("error", "Error en «Mantener posición» (deja de corregir): %s" % e)
                time.sleep(1)

    def _paso_sujecion(self, ultimo_reg):
        ahora = time.monotonic()
        cam = self.camara
        activa = self.sujecion["activa"] and cam is not None and cam.activa
        if self.sujecion["activa"] and not activa:
            self.sujecion["activa"] = False
            self.log("aviso", "La cámara se ha detenido: «Mantener posición» desactivado")
        for d in list(self.drones.values()):
            if d.prueba_activa:
                continue                      # la "Prueba de respuesta" manda sus propias órdenes
            if not activa or d.estado != "conectado":
                d._mando = None
                continue
            nombre = self.nombre(d.address)
            v = d.vuelo()
            if v not in ("hovering", "flying") or ahora <= d._aterrizar_hasta:
                d._mando = None
                d._en_aire_desde = None
                if v in ("landed", "landing", "emergency"):
                    d.control = None
                    d._sin_etiqueta_desde = None
                d.sujecion_estado = "esperando" if v in ("takingoff",) else None
                continue
            # al despegar, el Mambo da un tirón de 20-40 cm en el primer segundo y medio: se deja que lo
            # resuelva él solo y la corrección empieza después (su sitio sigue siendo donde despegó)
            if d._en_aire_desde is None:
                d._en_aire_desde = ahora
            if ahora - d._en_aire_desde < self.SUJECION_ESPERA_DESPEGUE:
                d._mando = None
                d.sujecion_estado = "esperando"
                continue
            n = self.numero_etiqueta(d.address)
            lec = cam.lectura(n) if n is not None else None
            if lec is None or ahora - lec["visto"] > self.SUJECION_MAX_EDAD:
                d._mando = None
                d.sujecion_estado = "sin etiqueta"
                if d._sin_etiqueta_desde is None:
                    d._sin_etiqueta_desde = ahora
                    self.evento(d, "sujecion_sin_etiqueta")
                    if d.control is not None:
                        self.log("aviso", "%s: la cámara no ve su etiqueta, deja de corregir" % nombre)
                elif d.control is not None and ahora - d._sin_etiqueta_desde > self.SUJECION_PERDIDA_ATERRIZA:
                    ds = getattr(d.control, "_desvios", [])
                    pista = (". Se estaba alejando de su sitio a pesar de los toques: puede ser la orientación; "
                             "haz una «Prueba de respuesta»"
                             if getattr(d.control, "al_reves_seguidos", 0) or (len(ds) >= 2 and ds[-1] > ds[-2] + 3) else "")
                    self.log("error", "%s: %.1f s sin ver su etiqueta: aterrizando%s" % (nombre, self.SUJECION_PERDIDA_ATERRIZA, pista))
                    self.evento(d, "sujecion_aterriza", "sin etiqueta")
                    d.control = None
                    d.encolar("aterrizar", d._aterrizar, urgente=True)
                continue
            if d._sin_etiqueta_desde is not None and d.control is not None:
                self.log("ok", "%s: vuelve a ver su etiqueta, sigue corrigiendo" % nombre)
            d._sin_etiqueta_desde = None
            if d.control is None:
                objetivo = d.objetivo_despegue or (lec["x"], lec["y"])
                d.control = ControlToques(objetivo, self.sujecion["fuerza"])
                self.log("info", "%s: su sitio es x %d, y %d cm" % (nombre, round(objetivo[0]), round(objetivo[1])))
                self.evento(d, "sujecion_objetivo", "x=%.1f y=%.1f" % objetivo)
            c = d.control
            if lec["visto"] != c.ultimo_visto:
                c.ultimo_visto = lec["visto"]
                c.paso(lec["x"], lec["y"], lec["rumbo"], lec["visto"])
            # ¿se aleja de su sitio aunque se le corrige hacia él? Pasa con la orientación al revés
            # (la corrección empuja hacia el lado contrario): se corta en 1 s en vez de esperar a los 50 cm
            alejandose = False
            if getattr(c, "al_reves_seguidos", 0) >= 2:
                self.log("error", "%s: dos toques seguidos lo han movido al lado contrario: aterrizando. Lo más probable "
                                  "es la orientación: haz una «Prueba de respuesta»" % nombre)
                self.evento(d, "sujecion_aterriza", "toques al revés")
                d._mando = None
                d.control = None
                d.sujecion_estado = None
                d.encolar("aterrizar", d._aterrizar, urgente=True)
                continue
            if getattr(c, "vigilar_alejamiento", True) and c.desvio is not None and c.desvio > self.SUJECION_ALEJA_DESVIO:
                ex, ey = c.objetivo[0] - lec["x"], c.objetivo[1] - lec["y"]
                alejandose = -(c.vel[0] * ex + c.vel[1] * ey) / c.desvio > self.SUJECION_ALEJA_VEL
            if not alejandose:
                d._alejandose_desde = None
            elif d._alejandose_desde is None:
                d._alejandose_desde = ahora
            elif ahora - d._alejandose_desde > self.SUJECION_ALEJA_TIEMPO:
                self.log("error", "%s: la corrección lo aleja de su sitio en vez de acercarlo: aterrizando. "
                                  "Lo más probable es la orientación (¿morro al revés al pulsar «Fijar orientación»?)" % nombre)
                self.evento(d, "sujecion_aterriza", "se aleja (desvio %.1f cm)" % c.desvio)
                d._mando = None
                d.control = None
                d._alejandose_desde = None
                d.sujecion_estado = None
                d.encolar("aterrizar", d._aterrizar, urgente=True)
                continue
            if c.desvio is not None and c.desvio > self.SUJECION_MAX_DESVIO:
                pista = (" mientras se le corregía hacia él: lo más probable es la orientación (¿morro al revés al "
                         "pulsar «Fijar orientación»?). Haz una «Prueba de respuesta»"
                         if d._alejandose_desde is not None or getattr(c, "al_reves_seguidos", 0) else "")
                self.log("error", "%s: se ha alejado %.0f cm de su sitio%s: aterrizando" % (nombre, c.desvio, pista))
                self.evento(d, "sujecion_aterriza", "desvio %.1f cm" % c.desvio)
                d._mando = None
                d.control = None
                d.sujecion_estado = None
                d.encolar("aterrizar", d._aterrizar, urgente=True)
                continue
            if hasattr(c, "mando"):
                m = c.mando(ahora)
                d._mando = (m[0], m[1], ahora) if m is not None else None
                if getattr(c, "ultimo_resultado", None):
                    self.registro.evento(nombre, d.address, "toque", c.ultimo_resultado, d.bateria(), v)
                    c.ultimo_resultado = None
            else:
                d._mando = (c.salida[0], c.salida[1], ahora)
            d.sujecion_estado = "corrigiendo"
            # para ajustar en vuelos reales: cada 0,25 s una fila en el CSV
            if ahora - ultimo_reg.get(d.address, 0) >= 0.25:
                ultimo_reg[d.address] = ahora
                self.registro.evento(nombre, d.address, "sujecion",
                                     "x=%.1f y=%.1f rumbo=%.0f obj=%.1f,%.1f desvio=%.1f vx=%.1f vy=%.1f roll=%d pitch=%d"
                                     % (lec["x"], lec["y"], lec["rumbo"], c.objetivo[0], c.objetivo[1], c.desvio,
                                        c.vel[0], c.vel[1], c.salida[0], c.salida[1]), d.bateria(), v)

    # ---------------- prueba de respuesta: hacia dónde y con cuánta fuerza responde a cada orden ----------------
    PRUEBA_ESPERA = 4.0        # s quieto tras quedarse en el aire: el tirón del despegue dura ~2,5 s
    PRUEBA_FUERZA = 30         # % de inclinación de cada empujón
    PRUEBA_EMPUJON = 1.0       # s que dura cada empujón (bastante más que el retraso de ~0,4 s)
    PRUEBA_PAUSA = 2.0         # s entre empujones: el Mambo se estabiliza solo
    PRUEBA_MAX_DESVIO = 90.0   # cm desde donde despegó -> se corta y aterriza
    # un empujón por eje: con eso se ve hacia dónde responde cada uno (y si uno va al revés que el otro)
    # cada eje en los dos sentidos: lo que el dron haga por su cuenta (deriva, tirón) sale igual en los dos y se
    # cancela al restarlos; la respuesta a la orden sale con signo contrario y se suma
    PRUEBA_FASES = (("delante", 0, 1), ("atras", 0, -1), ("derecha", 1, 0), ("izquierda", -1, 0))

    def prueba_respuesta(self, addresses):
        sel = self._sel(addresses or [])
        if len(sel) != 1:
            return {"ok": False, "error": "Selecciona un solo dron para la prueba de respuesta"}
        d = sel[0]
        cam = self.camara
        if cam is None or not cam.activa:
            return {"ok": False, "error": "Inicia la cámara antes de la prueba de respuesta"}
        if self.sujecion["activa"]:
            return {"ok": False, "error": "Desactiva «Mantener posición» antes de la prueba de respuesta"}
        n = self.numero_etiqueta(d.address)
        if n is None:
            return {"ok": False, "error": "Ponle de nombre «Dron N» para que la cámara sepa cuál es su etiqueta"}
        p = self.posicion_dron(d.address)
        if p is None:
            return {"ok": False, "error": "La cámara no ve la etiqueta de %s" % self.nombre(d.address)}
        if d.prueba_activa:
            return {"ok": False, "error": "Ya hay una prueba en marcha"}
        r = self.despegar([d.address])
        if not r.get("ok"):
            return r
        d.prueba_activa = True
        threading.Thread(target=self._hilo_prueba, args=(d, n, (p["x"], p["y"])), name="prueba", daemon=True).start()
        self.log("info", "Prueba de respuesta de %s: espera %.1f s quieto y da empujones de %d %% durante %.0f s hacia "
                         "delante, atrás, derecha e izquierda, con pausas; después aterriza solo"
                 % (self.nombre(d.address), self.PRUEBA_ESPERA, self.PRUEBA_FUERZA, self.PRUEBA_EMPUJON))
        return {"ok": True}

    def aplicar_prueba(self, addresses):
        """Corrige la orientación de la etiqueta con lo que midió la última "Prueba de respuesta"."""
        sel = self._sel(addresses or [])
        if len(sel) != 1:
            return {"ok": False, "error": "Selecciona un solo dron"}
        d = sel[0]
        res = self.ultima_prueba.get(d.address)
        if not res:
            return {"ok": False, "error": "Ese dron no tiene una prueba de respuesta reciente"}
        if res["veredicto"] not in ("girado", "al_reves", "bien") or res.get("giro") is None:
            return {"ok": False, "error": "La última prueba no se puede aplicar (%s)" % res["veredicto"]}
        if d.en_vuelo():
            return {"ok": False, "error": "Aterriza antes de aplicar el resultado"}
        n = self.numero_etiqueta(d.address)
        a = self._leer_ajustes_camara()
        viejo = float(a["giros"].get(str(n), 0.0))
        nuevo = round(((viejo - res["giro"]) + 180) % 360 - 180, 1)
        a["giros"][str(n)] = nuevo
        self._guardar_ajustes_camara(a)
        self._aplicar_ajustes_camara()
        self.ultima_prueba.pop(d.address, None)
        self.log("ok", "%s: orientación corregida con la prueba de respuesta (%+.0f°): la flecha apunta ahora hacia "
                       "donde el dron avanza. Repite la prueba para comprobar que sale «responde BIEN»"
                 % (self.nombre(d.address), -res["giro"]))
        self.evento(d, "prueba_aplicada", "giro etiqueta %s -> %s" % (viejo, nuevo))
        return {"ok": True, "giro": nuevo}

    def _hilo_prueba(self, d, n, inicio):
        nombre = self.nombre(d.address)
        cam = self.camara
        muestras = []                                   # (t, fase, x, y, rumbo, roll, pitch)
        motivo = None
        ultimo = [None]

        def leer(fase, roll, pitch):
            ahora = time.monotonic()
            if d.vuelo() not in ("hovering", "flying") or ahora <= d._aterrizar_hasta or not d.prueba_activa:
                return "se interrumpió (aterrizaje o pérdida de vuelo)"
            lec = cam.lectura(n) if cam is not None else None
            if lec is None or ahora - lec["visto"] > 1.0:
                return "la cámara perdió su etiqueta"
            if math.hypot(lec["x"] - inicio[0], lec["y"] - inicio[1]) > self.PRUEBA_MAX_DESVIO:
                return "se alejó más de %d cm de donde despegó" % self.PRUEBA_MAX_DESVIO
            if lec["visto"] != ultimo[0]:
                ultimo[0] = lec["visto"]
                muestras.append((lec["visto"], fase, lec["x"], lec["y"], lec["rumbo"], roll, pitch))
                self.registro.evento(nombre, d.address, "prueba", "fase=%s x=%.1f y=%.1f rumbo=%.1f roll=%d pitch=%d"
                                     % (fase, lec["x"], lec["y"], lec["rumbo"], roll, pitch), d.bateria(), d.vuelo())
            return None

        try:
            t0 = time.monotonic()
            while d.vuelo() not in ("hovering", "flying"):
                if time.monotonic() - t0 > 10:
                    motivo = "no llegó a quedarse en el aire"
                    return
                time.sleep(0.05)
            plan = [("espera", 0, 0, self.PRUEBA_ESPERA)]
            for fase, sr, sp in self.PRUEBA_FASES:
                plan.append((fase, sr * self.PRUEBA_FUERZA, sp * self.PRUEBA_FUERZA, self.PRUEBA_EMPUJON))
                plan.append(("pausa", 0, 0, self.PRUEBA_PAUSA))
            for fase, roll, pitch, dur in plan:
                ti = time.monotonic()
                while time.monotonic() - ti < dur:
                    motivo = leer(fase, roll, pitch)
                    if motivo:
                        return
                    # empujones: se pilota (PCMD flag 1); en la espera el Mambo se pilota solo
                    d._mando = (roll, pitch, time.monotonic()) if (roll or pitch) else None
                    time.sleep(0.02)
            leer("fin", 0, 0)
        except Exception as e:
            motivo = "error: %s" % e
        finally:
            d._mando = None
            d.prueba_activa = False
            self.aterrizar([d.address])
            if motivo:
                self.log("aviso", "%s: prueba de respuesta interrumpida: %s" % (nombre, motivo))
                self.evento(d, "prueba_interrumpida", motivo)
            try:
                res = analizar_respuesta(muestras, self.PRUEBA_FUERZA, self.PRUEBA_EMPUJON)
            except Exception as e:
                res = None
                self.log("aviso", "%s: no se pudo analizar la prueba (%s)" % (nombre, e))
            if res is not None:
                self.ultima_prueba[d.address] = res
                self.log("ok" if res["veredicto"] == "bien" else "aviso", "%s, prueba de respuesta: %s" % (nombre, res["texto"]))
                self.evento(d, "prueba_resultado", "giro=%s fuerza=%.2f veredicto=%s detalle=%s"
                            % (res["giro"], res["fuerza"], res["veredicto"], res["detalle"]))
            elif not motivo:
                self.log("aviso", "%s: la prueba no dio datos suficientes para analizarla" % nombre)

    # ---------------- vigilancia ----------------
    def _vigilancia(self):
        avisado = False
        while True:
            time.sleep(1)
            try:
                sin_contacto = time.monotonic() - self.ultimo_contacto
                en_vuelo = [d for d in list(self.drones.values()) if d.en_vuelo()]
                if sin_contacto > 5 and en_vuelo:
                    if not avisado:
                        self.log("aviso", "La página no responde desde hace %d s: aterrizando todos" % sin_contacto)
                        self.evento(None, "vigilancia_aterriza", "página sin respuesta %d s" % sin_contacto)
                        self.aterrizar(None)
                        avisado = True
                else:
                    avisado = False
            except Exception as e:
                # la vigilancia no puede morir nunca: si algo falla, se anota y sigue
                self.log("error", "Error en la vigilancia (sigue activa): %s" % e)

    def cerrar(self):
        """Aterriza lo que esté en vuelo y desconecta todo (al cerrar el panel)."""
        self.aterrizar(None)
        for d in self.drones.values():
            d.desconectar()
        limite = time.monotonic() + 10
        for d in self.drones.values():
            if d._hilo is not None:
                d._hilo.join(max(0.1, limite - time.monotonic()))
        if self.camara is not None:
            self.camara.detener()
        self.registro.cerrar()
