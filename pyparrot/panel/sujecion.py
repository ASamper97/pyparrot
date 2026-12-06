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
