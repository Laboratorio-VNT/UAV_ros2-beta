#!/usr/bin/env python3
"""Geometría de la inspección orbital: rodear un objetivo parando en sus caras.

Igual que `avoidance.py`, este módulo es Python puro (sin rclpy) a propósito: la
maniobra se puede probar en un intérprete sin levantar PX4 ni la simulación.

Marco: todo en el NED de PX4, con ángulos en radianes, 0 = Norte y positivo
hacia el Este, igual que `TrajectorySetpoint.yaw`. Los puntos son `(norte, este)`.

La idea de la órbita:

    Se avanza un ÁNGULO alrededor del objetivo, no una recta hacia el próximo
    punto. Es la diferencia entre bordear al objetivo y pasarle por encima: una
    recta entre dos puntos opuestos del círculo cruza justo por el centro, que
    es donde está la persona.

Y el detalle que hace que salga redonda:

    El ángulo sólo avanza cuando el dron viene siguiendo la referencia. Si se
    traba (viento, saturación, el esquive), el ángulo se congela y la zanahoria
    lo espera. Sin ese freno, theta seguiría integrando en lazo abierto y el
    recorte de `max_lead` terminaría poniendo la referencia sobre una cuerda del
    círculo — con suficiente atraso, sobre el objetivo mismo.
"""

import math
from dataclasses import dataclass

SIDE_CW = 1     # sentido horario visto desde arriba (el ángulo NED crece)
SIDE_CCW = -1


def wrap_pi(angle):
    """Normaliza un ángulo al rango [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def distance_2d(a_ne, b_ne):
    return math.hypot(b_ne[0] - a_ne[0], b_ne[1] - a_ne[1])


def bearing_between(from_ne, to_ne):
    """Rumbo NED que va de un punto a otro."""
    return math.atan2(to_ne[1] - from_ne[1], to_ne[0] - from_ne[0])


def point_on_circle(center_ne, radius, angle):
    """Punto del círculo a `angle` radianes del centro."""
    return (center_ne[0] + radius * math.cos(angle),
            center_ne[1] + radius * math.sin(angle))


def standoff_point(target_ne, position_ne, radius):
    """Punto de aproximación: sobre el círculo, del lado en el que ya estamos.

    Acercarse por el lado más cercano evita cruzar por encima del objetivo, y
    hace que la primera cara no cueste ningún desplazamiento extra.
    """
    bearing = bearing_between(target_ne, position_ne)
    if distance_2d(target_ne, position_ne) < 1e-3:
        bearing = 0.0          # justo encima: hay que elegir un lado igual
    return point_on_circle(target_ne, radius, bearing)


@dataclass
class OrbitCommand:
    """Lo que la órbita le pide al nodo en este ciclo."""

    carrot_ne: tuple
    face_index: int
    holding: bool
    done: bool
    reason: str


class OrbitPlanner:
    """Recorre el círculo alrededor de un objetivo parando en cada cara.

    El centro se **latchea** al arrancar y no se vuelve a tocar. Un tracker que
    tiembla un metro movería el círculo bajo el dron veinte veces por segundo; y
    además, con el centro fijo, perder el objetivo a mitad de maniobra deja de
    ser un problema: la geometría se termina igual.
    """

    def __init__(self, radius, faces=4, direction=SIDE_CW, angular_speed=0.11,
                 face_tolerance=0.6, hold_sec=3.0, settle_speed=0.3):
        self.radius = radius
        self.faces = max(int(faces), 1)
        self.direction = direction
        self.angular_speed = angular_speed
        self.face_tolerance = face_tolerance
        self.hold_sec = hold_sec
        self.settle_speed = settle_speed

        self.center_ne = None
        self._theta = 0.0
        self._theta_start = 0.0
        self._face = 0
        self._holding = False
        self._hold_started = 0.0
        self._done = False

    # ------------------------------------------------------------------
    def start(self, center_ne, position_ne):
        """Latchea el centro y arranca la órbita desde donde está el dron.

        La cara 0 es el rumbo de aproximación, así que llegar a ella no cuesta
        vuelo: el dron ya está ahí.
        """
        self.center_ne = tuple(center_ne)
        self._theta_start = bearing_between(self.center_ne, position_ne)
        self._theta = self._theta_start
        self._face = 0
        self._holding = False
        self._hold_started = 0.0
        self._done = False

    @property
    def done(self):
        return self._done

    @property
    def face_index(self):
        return self._face

    def face_angle(self, index):
        """Ángulo absoluto de la cara `index` alrededor del objetivo."""
        return self._theta_start + self.direction * index * (2.0 * math.pi / self.faces)

    def face_point(self, index):
        return point_on_circle(self.center_ne, self.radius, self.face_angle(index))

    # ------------------------------------------------------------------
    def update(self, now, dt, position_ne, ground_speed, tracking_ok):
        """Avanza la maniobra un ciclo y devuelve la referencia a publicar.

        `tracking_ok` lo decide el nodo: es "el dron viene siguiendo la
        zanahoria". Cuando es False el ángulo no avanza — ver el docstring del
        módulo.
        """
        if self.center_ne is None or self._done:
            return OrbitCommand(carrot_ne=self.center_ne, face_index=self._face,
                                holding=False, done=True, reason='órbita terminada')

        face_point = self.face_point(self._face)

        if self._holding:
            elapsed = now - self._hold_started
            if elapsed >= self.hold_sec:
                self._face += 1
                self._holding = False
                if self._face >= self.faces:
                    self._done = True
                    return OrbitCommand(
                        carrot_ne=face_point, face_index=self.faces - 1,
                        holding=False, done=True,
                        reason=f'{self.faces} caras inspeccionadas')
                return OrbitCommand(
                    carrot_ne=face_point, face_index=self._face, holding=False,
                    done=False, reason=f'yendo a la cara {self._face + 1}/{self.faces}')
            # Durante el hold la referencia se clava en el punto de la cara, no
            # en la posición actual: si se re-anclara donde el dron derivó, la
            # cara se iría corriendo unos grados en cada parada.
            return OrbitCommand(
                carrot_ne=face_point, face_index=self._face, holding=True, done=False,
                reason=f'cara {self._face + 1}/{self.faces}: {elapsed:.1f}/{self.hold_sec:.1f} s')

        # ¿Llegamos a la cara? Se exige estar cerca Y estar quieto: el hold
        # arranca cuando llegó el DRON, no cuando llegó el ángulo. Si se contara
        # sólo theta, el dron estaría todavía hasta max_lead atrás y las "4 caras
        # a 90°" saldrían a 60° y 120°, con las fotos sacadas en movimiento.
        if (distance_2d(position_ne, face_point) <= self.face_tolerance
                and ground_speed <= self.settle_speed):
            self._holding = True
            self._hold_started = now
            self._theta = self.face_angle(self._face)
            return OrbitCommand(
                carrot_ne=face_point, face_index=self._face, holding=True, done=False,
                reason=f'cara {self._face + 1}/{self.faces}: 0.0/{self.hold_sec:.1f} s')

        if tracking_ok:
            target_angle = self.face_angle(self._face)
            remaining = self.direction * wrap_pi(
                (target_angle - self._theta) * self.direction)
            step = self.angular_speed * dt
            if abs(remaining) <= step:
                self._theta = target_angle
            else:
                self._theta += math.copysign(step, remaining)

        return OrbitCommand(
            carrot_ne=point_on_circle(self.center_ne, self.radius, self._theta),
            face_index=self._face, holding=False, done=False,
            reason=f'rodeando hacia la cara {self._face + 1}/{self.faces}')


# ----------------------------------------------------------------------
# Selección de objetivos
# ----------------------------------------------------------------------
def select_target(targets, position_ne, inspected_ids, inspected_positions,
                  dedupe_radius, max_range=0.0, max_stddev=0.0):
    """Elige el próximo objetivo a inspeccionar: el más cercano que falte.

    `targets` son objetos con `.id`, `.class_id`, `.position` (con `.x`/`.y`) y
    `.position_stddev` — sirve tanto un `uav_msgs/Target` como un doble de test.

    Devuelve `(elegido, descartados)`. `descartados` son los que se saltearon por
    deduplicación, con el motivo: hay que loguearlos, porque es la única forma de
    distinguir "no repite objetivos" de "descartó en silencio uno de verdad".
    """
    skipped = []
    best, best_distance = None, None

    for target in targets:
        point = (target.position.x, target.position.y)

        if target.id in inspected_ids:
            continue

        # Respaldo por posición: si el tracker se reinicia, los ids arrancan de
        # cero y un objetivo ya inspeccionado volvería a aparecer como nuevo.
        near = _nearest(point, inspected_positions)
        if near is not None and near <= dedupe_radius:
            skipped.append((target, f'a {near:.1f} m de uno ya inspeccionado'))
            continue

        if max_stddev > 0.0 and _is_uncertain(target, max_stddev):
            skipped.append((target, f'pista poco firme (σ={target.position_stddev:.1f} m)'))
            continue

        distance = distance_2d(position_ne, point)
        if max_range > 0.0 and distance > max_range:
            continue

        if best_distance is None or distance < best_distance:
            best, best_distance = target, distance

    return best, skipped


def _is_uncertain(target, max_stddev):
    stddev = getattr(target, 'position_stddev', float('nan'))
    # NaN = todavía no hay dispersión medible (una sola observación). No es
    # motivo para descartar: `min_hits` del tracker ya filtra las pistas verdes.
    return math.isfinite(stddev) and stddev > max_stddev


def _nearest(point, others):
    if not others:
        return None
    return min(distance_2d(point, other) for other in others)
