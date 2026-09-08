#!/usr/bin/env python3
"""Detección de obstáculos y planificación de la maniobra de esquive.

Este módulo es Python puro (sin rclpy) a propósito: la geometría del esquive se
puede probar en un intérprete sin levantar la simulación entera.

Todo lo que sale de acá está en el marco **NED** de PX4: los ángulos son yaw en
radianes con 0 = Norte y sentido positivo hacia el Este (horario visto desde
arriba), igual que `TrajectorySetpoint.yaw`. Los vectores dirección son
`(delta_norte, delta_este)` unitarios.
"""

import math
from dataclasses import dataclass, field

INF = float('inf')

SIDE_RIGHT = 1
SIDE_LEFT = -1


def wrap_pi(angle):
    """Normaliza un ángulo al rango [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def unit_from_bearing(bearing):
    """Vector unitario (norte, este) para un rumbo NED."""
    return (math.cos(bearing), math.sin(bearing))


def bearing_between(from_ne, to_ne):
    """Rumbo NED que va de un punto a otro."""
    return math.atan2(to_ne[1] - from_ne[1], to_ne[0] - from_ne[0])


def distance_2d(a_ne, b_ne):
    return math.hypot(b_ne[0] - a_ne[0], b_ne[1] - a_ne[1])


@dataclass
class Reading:
    """Última lectura de un sensor de distancia."""

    bearing: float          # rumbo del haz relativo al morro del dron (rad, + a la derecha)
    distance: float         # metros; INF cuando el haz no golpeó nada
    stamp: float            # segundos (reloj del nodo)


class ObstacleMonitor:
    """Agrega varios `sensor_msgs/Range` en una vista por sectores.

    Cosys-AirSim devuelve exactamente `max_distance` cuando el rayo no choca con
    nada, así que una lectura pegada al máximo se traduce a INF: "no hay nada",
    no "hay algo lejos". Sin esa distinción el mínimo frontal nunca sería
    infinito y el dron creería tener siempre una pared adelante.
    """

    def __init__(self, front_cone_deg=40.0, side_cone_deg=(30.0, 170.0),
                 stale_timeout=1.0, max_range_margin=0.05, center_deadband_deg=5.0):
        self._front_cone = math.radians(front_cone_deg)
        self._center_deadband = math.radians(center_deadband_deg)
        self._side_min = math.radians(side_cone_deg[0])
        self._side_max = math.radians(side_cone_deg[1])
        self._stale_timeout = stale_timeout
        self._max_range_margin = max_range_margin
        self._readings = {}
        self._ever_received = False

    def update(self, name, bearing, distance, max_range, stamp):
        """Registra una lectura. `distance`/`max_range` en metros.

        Cosys-AirSim puede entregar una lectura basura (0 o incluso negativa)
        en el primer instante tras el spawn, antes de que el motor de físicas
        termine de asentar la posición del dron y el raycast del sensor tenga
        una geometría real contra la cual medir. Una distancia negativa no
        existe físicamente, así que se descarta igual que el infinito: mejor
        "no hay dato" que un obstáculo fantasma a -0.1 m que congele la misión.
        """
        self._ever_received = True
        if (not math.isfinite(distance) or distance < 0.0
                or distance >= max_range - self._max_range_margin):
            distance = INF
        self._readings[name] = Reading(bearing=wrap_pi(bearing), distance=distance, stamp=stamp)

    @property
    def has_sensors(self):
        return self._ever_received

    def _fresh(self, now):
        return [r for r in self._readings.values() if now - r.stamp <= self._stale_timeout]

    def all_stale(self, now):
        """True si había sensores publicando y ahora ninguno está fresco."""
        return self._ever_received and not self._fresh(now)

    def front_min(self, now):
        """Distancia mínima dentro del cono frontal y el rumbo del haz que la ve.

        Devuelve `(INF, 0.0)` si no hay nada (o no hay sensores frescos).
        """
        best_d, best_b = INF, 0.0
        for r in self._fresh(now):
            if abs(r.bearing) <= self._front_cone and r.distance < best_d:
                best_d, best_b = r.distance, r.bearing
        return best_d, best_b

    def side_clearance(self, now, side):
        """Espacio libre hacia un costado: la mayor lectura de ese lado.

        Se usa el máximo y no el mínimo porque la pregunta es "¿por dónde hay
        salida?", y alcanza con que un haz de ese lado esté despejado.
        """
        best = 0.0
        seen = False
        for r in self._fresh(now):
            magnitude = abs(r.bearing)
            if not (self._side_min <= magnitude <= self._side_max):
                continue
            if (r.bearing >= 0) != (side == SIDE_RIGHT):
                continue
            seen = True
            best = max(best, r.distance)
        return best if seen else INF

    def front_half_min(self, now, side):
        """Lectura más corta de una mitad del cono frontal.

        Sirve de pista sobre hacia dónde termina la pared: si los haces de un
        lado la ven más lejos, el borde probablemente esté para ese lado.
        """
        best = INF
        for r in self._fresh(now):
            # El haz central mira a las dos mitades por igual: si se lo contara
            # en una de ellas, la comparación quedaría sesgada hacia ese lado y
            # el dron elegiría siempre el mismo costado ante una pared simétrica.
            if not (self._center_deadband < abs(r.bearing) <= self._front_cone):
                continue
            if (r.bearing >= 0) != (side == SIDE_RIGHT):
                continue
            best = min(best, r.distance)
        return best

    def min_lateral(self, now, side):
        """La lectura más corta de un costado: sirve para detectar que nos vamos
        a raspar mientras derrapamos hacia ese lado."""
        best = INF
        for r in self._fresh(now):
            magnitude = abs(r.bearing)
            if not (self._side_min <= magnitude <= self._side_max):
                continue
            if (r.bearing >= 0) != (side == SIDE_RIGHT):
                continue
            best = min(best, r.distance)
        return best

    def debug_snapshot(self, now):
        """Todas las lecturas crudas, para diagnosticar sin adivinar.

        `front_half_min`/`min_lateral`/`side_clearance` combinan varios
        sensores en un solo número; esto devuelve cada uno por separado.
        """
        parts = []
        for name, r in sorted(self._readings.items()):
            age = now - r.stamp
            fresh = 'fresco' if age <= self._stale_timeout else f'viejo {age:.2f}s'
            dist = 'inf' if r.distance == INF else f'{r.distance:.2f}'
            parts.append(f'{name}={dist}m@{math.degrees(r.bearing):+.0f}°({fresh})')
        return ' '.join(parts) if parts else '(sin lecturas)'


@dataclass
class AvoidanceCommand:
    """Qué hacer este ciclo, según la evasión."""

    active: bool = False            # False -> el nodo sigue navegando normal
    direction: tuple = None         # (norte, este) unitario; None = mantener posición
    yaw: float = None               # yaw deseado; None = el nodo decide
    failed: bool = False            # se agotó max_detour, la maniobra no prospera
    reason: str = ''
    lateral: float = 0.0            # desplazamiento lateral acumulado en la maniobra


@dataclass
class DetourPlanner:
    """Esquive tipo *bug*: derrapar de costado hasta despejar, cruzar, seguir.

    La secuencia es:

    1. ``CLEAR``    — nada adelante, el nodo navega derecho al waypoint.
    2. ``SIDESTEP`` — algo a menos de ``trigger_distance``: nos movemos de
       costado (perpendicular al rumbo al waypoint) manteniendo el yaw apuntando
       a la pared, para que el sensor frontal la siga viendo mientras la
       bordeamos.
    3. ``BYPASS``   — el frente quedó libre ``clear_hold`` segundos seguidos:
       avanzamos ``bypass_distance`` en el rumbo original para pasar el borde
       del obstáculo antes de volver a apuntar al waypoint.

    Si durante el ``BYPASS`` vuelve a aparecer pared (típico en un muro largo),
    se vuelve a ``SIDESTEP`` **sin** reiniciar el contador lateral: así
    ``max_detour`` acota la maniobra completa y no cada tramo suelto, que es lo
    que evita quedar dando vueltas para siempre en una esquina cóncava.
    """

    trigger_distance: float = 5.0
    clear_distance: float = 7.0
    emergency_distance: float = 2.0
    bypass_distance: float = 3.0
    max_detour: float = 25.0
    trigger_hold: float = 0.3
    clear_hold: float = 0.7
    blocked_hold: float = 0.4
    preferred_side: int = SIDE_RIGHT

    _TIE = 0.5  # m: diferencia mínima para considerar que un lado gana

    _state: str = field(default='CLEAR', init=False)
    _side: int = field(default=SIDE_RIGHT, init=False)
    _side_switched: bool = field(default=False, init=False)
    _entry_ne: tuple = field(default=None, init=False)
    _wall_bearing: float = field(default=0.0, init=False)
    _bypass_start_ne: tuple = field(default=None, init=False)
    _clear_since: float = field(default=None, init=False)
    _last_escape: tuple = field(default=None, init=False)
    _both_blocked_since: float = field(default=None, init=False)
    _trigger_since: float = field(default=None, init=False)

    def reset(self, forget_escape=False):
        self._state = 'CLEAR'
        self._side_switched = False
        self._entry_ne = None
        self._bypass_start_ne = None
        self._clear_since = None
        self._both_blocked_since = None
        self._trigger_since = None
        if forget_escape:
            self._last_escape = None

    @property
    def state(self):
        return self._state

    def update(self, now, position_ne, bearing_to_target, monitor):
        front_d, _ = monitor.front_min(now)

        if self._state == 'CLEAR':
            if front_d >= self.trigger_distance:
                self._trigger_since = None
                return AvoidanceCommand(active=False)
            # Se exige que la lectura corta persista un rato antes de arrancar
            # la maniobra — mismo principio que `clear_hold` en el sentido
            # contrario. Se vio en vuelo real: un glitch sincronizado de los
            # sensores puede durar bien menos de un segundo y despejarse solo;
            # sin este freno, cada uno de esos glitches saca al dron de su
            # rumbo para bordear un obstáculo que nunca estuvo.
            if self._trigger_since is None:
                self._trigger_since = now
            if now - self._trigger_since < self.trigger_hold:
                return AvoidanceCommand(active=False)
            # Entrada a la maniobra: se congela el rumbo con el que chocamos y
            # se elige el lado una sola vez, para no oscilar ciclo a ciclo.
            self._trigger_since = None
            self._state = 'SIDESTEP'
            self._entry_ne = position_ne
            self._wall_bearing = bearing_to_target
            self._side = self._choose_side(now, monitor)
            self._side_switched = False
            self._clear_since = None

        lateral = distance_2d(self._entry_ne, position_ne) if self._entry_ne else 0.0
        if lateral > self.max_detour:
            return AvoidanceCommand(active=True, direction=None, yaw=self._wall_bearing,
                                    failed=True, lateral=lateral,
                                    reason=f'sin salida tras {lateral:.1f} m de rodeo')

        if self._state == 'SIDESTEP':
            return self._sidestep(now, position_ne, front_d, lateral, monitor)

        return self._bypass(now, position_ne, front_d, lateral)

    def _choose_side(self, now, monitor):
        """Por qué lado bordear. Se decide una sola vez, al entrar en la maniobra.

        Con un puñado de haces fijos la decisión es local y puede errar, así que
        se encadenan cuatro criterios de más a menos informado. El umbral de
        `_TIE` evita que el ruido del sensor decida por nosotros.
        """
        # 1. ¿Hay lugar para derrapar? Es evidencia directa.
        right = monitor.side_clearance(now, SIDE_RIGHT)
        left = monitor.side_clearance(now, SIDE_LEFT)
        if abs(right - left) > self._TIE and not (right == INF and left == INF):
            return SIDE_RIGHT if right > left else SIDE_LEFT

        # 2. ¿Para qué lado se aleja la pared? Ahí suele estar el borde.
        front_right = monitor.front_half_min(now, SIDE_RIGHT)
        front_left = monitor.front_half_min(now, SIDE_LEFT)
        if abs(front_right - front_left) > self._TIE and not (front_right == INF and front_left == INF):
            return SIDE_RIGHT if front_right > front_left else SIDE_LEFT

        # 3. Empate real. Si ya salimos de un obstáculo antes, repetimos la
        #    dirección *en el marco del mundo*: en una misión de ida y vuelta,
        #    el hueco por el que pasamos a la ida sigue estando en el mismo
        #    lugar a la vuelta, aunque venga por el otro costado del dron.
        if self._last_escape is not None:
            right_dir = unit_from_bearing(self._wall_bearing + math.pi / 2)
            dot = right_dir[0] * self._last_escape[0] + right_dir[1] * self._last_escape[1]
            if abs(dot) > 0.1:
                return SIDE_RIGHT if dot > 0 else SIDE_LEFT

        # 4. Sin información: lo que diga el parámetro.
        return self.preferred_side

    def _sidestep(self, now, position_ne, front_d, lateral, monitor):
        # ¿El costado por el que queremos salir también está tapado?
        if monitor.min_lateral(now, self._side) < self.emergency_distance:
            if self._side_switched:
                # Antes de rendirse, se exige que "los dos lados tapados"
                # persista un rato — igual que `clear_hold` para el sentido
                # contrario. Se comprobó en vuelo real: los cinco sensores
                # pueden entregar una lectura corta sincronizada y transitoria
                # (un glitch de arranque, no un obstáculo de verdad) que se
                # despeja sola en menos de un segundo. Sin este freno, un solo
                # par de ciclos malos aborta la misión entera.
                if self._both_blocked_since is None:
                    self._both_blocked_since = now
                elif now - self._both_blocked_since >= self.blocked_hold:
                    return AvoidanceCommand(active=True, direction=None, yaw=self._wall_bearing,
                                            failed=True, lateral=lateral,
                                            reason='obstáculos a ambos lados')
                # Todavía dentro de la ventana de confirmación: frenar en el
                # lugar sin declarar fracaso ni volver a elegir lado.
                return AvoidanceCommand(active=True, direction=None, yaw=self._wall_bearing,
                                        lateral=lateral, reason='confirmando obstáculo a ambos lados')
            self._side = -self._side
            self._side_switched = True
            self._clear_since = None
        else:
            self._both_blocked_since = None

        if front_d >= self.clear_distance:
            # Se exige que el frente siga limpio un rato: un solo ciclo bueno
            # puede ser el hueco entre dos cajas, no el final de la pared.
            if self._clear_since is None:
                self._clear_since = now
            elif now - self._clear_since >= self.clear_hold:
                self._state = 'BYPASS'
                self._bypass_start_ne = position_ne
                self._clear_since = None
        else:
            self._clear_since = None

        direction = unit_from_bearing(self._wall_bearing + self._side * math.pi / 2)
        side_name = 'derecha' if self._side == SIDE_RIGHT else 'izquierda'
        return AvoidanceCommand(active=True, direction=direction, yaw=self._wall_bearing,
                                lateral=lateral,
                                reason=f'bordeando por la {side_name} ({front_d:.1f} m al frente)')

    def _bypass(self, now, position_ne, front_d, lateral):
        if front_d < self.trigger_distance:
            # Volvió a aparecer pared: seguimos bordeando por el mismo lado.
            self._state = 'SIDESTEP'
            self._clear_since = None
            return AvoidanceCommand(active=True,
                                    direction=unit_from_bearing(self._wall_bearing + self._side * math.pi / 2),
                                    yaw=self._wall_bearing, lateral=lateral,
                                    reason='la pared sigue, bordeando')

        traveled = distance_2d(self._bypass_start_ne, position_ne)
        if traveled >= self.bypass_distance:
            # Se recuerda por dónde se salió, en coordenadas del mundo, para
            # desempatar la próxima vez (ver _choose_side).
            self._last_escape = unit_from_bearing(self._wall_bearing + self._side * math.pi / 2)
            self.reset()
            return AvoidanceCommand(active=False, reason='obstáculo superado')

        return AvoidanceCommand(active=True, direction=unit_from_bearing(self._wall_bearing),
                                yaw=self._wall_bearing, lateral=lateral,
                                reason=f'cruzando el obstáculo ({traveled:.1f}/{self.bypass_distance:.1f} m)')
