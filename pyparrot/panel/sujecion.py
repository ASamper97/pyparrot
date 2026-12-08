"""
Mantener cada dron en su sitio con la cámara del techo (fase 3, parte 3).

La cámara da, unas 30 veces por segundo, dónde está la etiqueta de cada dron (x, y en cm, con
x a la derecha e y hacia arriba en la imagen) y hacia dónde mira (rumbo en grados, 0 = arriba en
la imagen, sentido horario). Con eso, este controlador calcula cuánto inclinar el dron:

- proporcional (KP): cuanto más lejos de su sitio, más inclina hacia él;
- derivativo (KD): si ya se está moviendo deprisa, frena, para no pasarse y oscilar;
- integral (KI): si hay un empuje constante (la deriva hacia atrás de los Mambo), lo va
  aprendiendo y lo compensa, con un límite para que no se acumule sin fin.

La corrección se calcula en el plano del suelo y se gira al sistema del propio dron
(delante/derecha) usando su rumbo, así que funciona mire hacia donde mire el dron.

Las salidas son roll y pitch en % de la inclinación máxima del Mambo (-100..100), como en el
mando: pitch positivo = hacia delante, roll positivo = hacia la derecha.
"""
import math


class ControlPosicion:
    KP = 0.6             # % de inclinación por cm de desvío
    KD = 0.5             # % por cm/s de velocidad
    KI = 0.12            # % por cm·s de desvío acumulado
    MAX_INCLINACION = 20  # % como máximo (de -100 a 100)
    MAX_INTEGRAL = 12    # % que puede aportar como mucho la parte acumulada
    SUAVIZADO_VEL = 0.4  # peso de cada medida nueva en la velocidad estimada (0..1)

    def __init__(self, objetivo, fuerza=1.0):
        self.objetivo = (float(objetivo[0]), float(objetivo[1]))
        self.fuerza = float(fuerza)
        self.integral = [0.0, 0.0]          # cm·s, en el plano del suelo
        self.vel = [0.0, 0.0]               # cm/s estimada
        self._ultima = None                 # (t, x, y) de la última medida usada
        self.ultimo_visto = None            # marca de tiempo de la última detección procesada
        self.salida = (0, 0)                # (roll, pitch) de la última vuelta
        self.desvio = None                  # cm hasta el objetivo

    def paso(self, x, y, rumbo, t):
        """Una medida nueva de la cámara -> (roll, pitch) en %."""
        kp, kd, ki = self.KP * self.fuerza, self.KD * self.fuerza, self.KI * self.fuerza
        ex, ey = self.objetivo[0] - x, self.objetivo[1] - y
        self.desvio = math.hypot(ex, ey)

        # velocidad a partir de medidas sucesivas (si hay un hueco largo, se empieza de cero)
        dt = None
        if self._ultima is not None:
            dt = t - self._ultima[0]
            if 0 < dt <= 0.5:
                a = self.SUAVIZADO_VEL
                self.vel[0] += a * ((x - self._ultima[1]) / dt - self.vel[0])
                self.vel[1] += a * ((y - self._ultima[2]) / dt - self.vel[1])
            else:
                self.vel = [0.0, 0.0]
                dt = None
        self._ultima = (t, x, y)

        # parte acumulada, con límite (y sin acumular mientras la salida está al tope)
        if dt is not None and ki > 0:
            saturada = math.hypot(*self.salida) >= self.MAX_INCLINACION - 0.5
            if not saturada:
                lim = self.MAX_INTEGRAL / ki
                self.integral[0] = max(-lim, min(lim, self.integral[0] + ex * dt))
                self.integral[1] = max(-lim, min(lim, self.integral[1] + ey * dt))

        ux = kp * ex + ki * self.integral[0] - kd * self.vel[0]
        uy = kp * ey + ki * self.integral[1] - kd * self.vel[1]

        # del suelo al dron: delante = (sen r, cos r), derecha = (cos r, -sen r)
        r = math.radians(rumbo)
        pitch = ux * math.sin(r) + uy * math.cos(r)
        roll = ux * math.cos(r) - uy * math.sin(r)
        n = math.hypot(roll, pitch)
        if n > self.MAX_INCLINACION:
            roll, pitch = roll * self.MAX_INCLINACION / n, pitch * self.MAX_INCLINACION / n
        self.salida = (int(round(roll)), int(round(pitch)))
        return self.salida


class ControlToques:
    """
    «Mantener posición» por toques cortos, pensado para una cámara lenta (5-10 imágenes nuevas/s por wifi).

    El Mambo ya se sujeta solo con su camarita hacia el suelo: lo que hace mal es irse poco a poco. Así que
    no se le pilota todo el rato; se le deja quieto por su cuenta y, cada CICLO segundos, se mira dónde está
    (mediana de las últimas medidas, que quita el ruido) y se le da un toque de TOQUE_S segundos inclinado
    hacia su sitio. Al acabar el toque se le suelta y él mismo frena.

    La fuerza del toque crece con lo lejos que está (KP) y con lo que lleva acumulado lejos (KI): si se va
    siempre hacia el mismo lado, los toques hacia el otro se van haciendo más fuertes hasta compensarlo.
    Con pocas imágenes por segundo funciona igual: cada decisión usa varias medidas y no necesita velocidad.

    Si tras varios toques seguidos está cada vez más lejos, es que los toques lo empujan al revés
    (orientación mal): al_reves_seguidos >= 2 hace que el panel lo aterrice.
    """
    CICLO = 1.0            # s entre decisiones (menos: el toque anterior aún no ha acabado de hacer efecto)
    TOQUE_S = 0.3          # s que dura cada toque
    ZONA = 5.0             # cm: más cerca de su sitio solo cuenta la parte acumulada
    KP = 1.5               # % de toque por cm de desvío
    KI = 0.6               # % de toque por cm·s acumulado
    MAX_I = 35.0           # % que puede aportar como mucho la parte acumulada
    MIN_PCT, MAX_PCT = 8, 50
    VENTANA = 0.5          # s de medidas para decidir dónde está

    def __init__(self, objetivo, fuerza=1.0):
        self.objetivo = (float(objetivo[0]), float(objetivo[1]))
        self.fuerza = float(fuerza)
        self.integral = [0.0, 0.0]          # cm·s en el plano del suelo
        self.hist = []                      # (t, x, y, rumbo)
        self.vel = [0.0, 0.0]
        self.desvio = None
        self.salida = (0, 0)
        self.ultimo_visto = None
        self.vigilar_alejamiento = False    # entre toques es normal que derive un poco: no se usa esa regla
        self._siguiente = None              # momento de la próxima decisión
        self._toque = None                  # (roll, pitch, hasta)
        self._desvios = []                  # desvío en cada decisión con toque, para ver si se aleja
        self.al_reves_seguidos = 0
        self.ultimo_resultado = None        # texto de la última decisión (para el registro)

    def paso(self, x, y, rumbo, t):
        """Una medida nueva de la cámara (se guarda; las decisiones se toman en mando())."""
        self.hist.append((t, x, y, rumbo))
        while self.hist and self.hist[0][0] < t - 2.0:
            self.hist.pop(0)
        self.desvio = math.hypot(self.objetivo[0] - x, self.objetivo[1] - y)
        v = [h for h in self.hist if h[0] >= t - 1.0]
        if len(v) >= 3 and v[-1][0] - v[0][0] > 0.3:
            dt = v[-1][0] - v[0][0]
            self.vel = [(v[-1][1] - v[0][1]) / dt, (v[-1][2] - v[0][2]) / dt]
        return self.salida

    def _posicion(self, ahora):
        v = [h for h in self.hist if h[0] >= ahora - self.VENTANA]
        if len(v) < 2:
            v = self.hist[-2:]
        if not v:
            return None
        xs = sorted(h[1] for h in v)
        ys = sorted(h[2] for h in v)
        return xs[len(xs) // 2], ys[len(ys) // 2], v[-1][3]

    def mando(self, ahora):
        """(roll, pitch) a enviar ahora, o None para dejar que el Mambo se sujete solo."""
        if self._toque is not None:
            if ahora < self._toque[2]:
                return self._toque[0], self._toque[1]
            self._toque = None
            self.salida = (0, 0)
        if self._siguiente is None:
            self._siguiente = ahora               # primera decisión enseguida
        if ahora < self._siguiente:
            return None
        self._siguiente = ahora + self.CICLO
        pos = self._posicion(ahora)
        if pos is None:
            return None
        x, y, rumbo = pos
        ex, ey = self.objetivo[0] - x, self.objetivo[1] - y
        dist = math.hypot(ex, ey)
        self.desvio = dist
        kp, ki = self.KP * self.fuerza, self.KI * self.fuerza
        lim = self.MAX_I / ki
        self.integral = [max(-lim, min(lim, self.integral[0] + ex * self.CICLO)),
                         max(-lim, min(lim, self.integral[1] + ey * self.CICLO))]
        p = kp if dist >= self.ZONA else 0.0
        ux, uy = p * ex + ki * self.integral[0], p * ey + ki * self.integral[1]
        pct = math.hypot(ux, uy)
        # ¿se aleja cada vez MÁS DEPRISA a pesar de los toques? Eso es que lo empujan hacia fuera (orientación
        # al revés). Si solo se aleja pero cada vez más despacio, es deriva que los toques aún no compensan.
        self._desvios = (self._desvios + [dist])[-3:]
        d_ = self._desvios
        if len(d_) == 3 and dist > 15 and d_[1] - d_[0] > 3 and d_[2] - d_[1] > d_[1] - d_[0] + 2:
            self.al_reves_seguidos += 1
        elif len(d_) >= 2 and d_[-1] < d_[-2]:
            self.al_reves_seguidos = 0
        if pct < self.MIN_PCT:
            self.ultimo_resultado = "x=%.1f y=%.1f desvio=%.1f sin toque" % (x, y, dist)
            return None
        k = max(self.MIN_PCT, min(self.MAX_PCT, pct)) / pct
        ux, uy = ux * k, uy * k
        r = math.radians(rumbo)
        pitch = ux * math.sin(r) + uy * math.cos(r)
        roll = ux * math.cos(r) - uy * math.sin(r)
        self._toque = (int(round(roll)), int(round(pitch)), ahora + self.TOQUE_S)
        self.salida = self._toque[:2]
        self.ultimo_resultado = ("x=%.1f y=%.1f desvio=%.1f toque roll=%d pitch=%d (acumulado %.0f%%)"
                                 % (x, y, dist, self.salida[0], self.salida[1],
                                    ki * math.hypot(*self.integral)))
        return self._toque[0], self._toque[1]
