#!/usr/bin/env python3
"""Geometría de cámara: pasar de una caja 2D de YOLO a un punto en el mundo.

Este módulo es Python puro (sin rclpy) a propósito, igual que
``uav_mission/avoidance.py``: la geometría se puede probar en un intérprete sin
levantar la simulación entera. Es justo lo que hay que hacer, porque un error de
signo acá no rompe nada visible — deja el objetivo unos metros corrido y el dron
orbita el lugar equivocado.

Los tres marcos que se cruzan:

    óptico (el de la imagen)   X derecha, Y abajo,   Z adelante   <- convención ROS
    FRD    (el cuerpo del dron) X adelante, Y derecha, Z abajo
    NED    (el mundo de PX4)    X Norte,   Y Este,   Z abajo

La cadena completa es::

    caja 2D --(altura real conocida)--> punto óptico
            --(swap de ejes)----------> punto FRD relativo a la cámara
            --(offset de montaje)-----> punto FRD relativo al centro del dron
            --(cuaternión de actitud)-> vector NED
            --(posición del dron)-----> punto NED absoluto

De dónde sale la distancia: la caja no la trae, se deduce del **alto en píxeles**
contra la altura real del objeto (modelo pinhole). Una persona de 1,70 m que
ocupa 60 px con fy=320 está a 320*1.70/60 = 9,1 m. El error es proporcional al
error de la altura asumida, así que una tabla clase->altura equivocada da un
punto 3D plausible pero falso.
"""

import math
from dataclasses import dataclass

# La cámara del dron mira al frente, montada 0.30 m adelante y 0.10 m arriba del
# centro (settings.json de Cosys-AirSim: X=0.30, Y=0.0, Z=-0.10 en FRD, sin
# rotación). En FRD la Z va hacia abajo, por eso "arriba" es negativo.
DEFAULT_CAMERA_OFFSET_FRD = (0.30, 0.0, -0.10)


@dataclass(frozen=True)
class Intrinsics:
    """Parámetros internos de la cámara, en píxeles."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int = 0
    height: int = 0

    @property
    def valid(self):
        return self.fx > 0.0 and self.fy > 0.0

    def vertical_half_fov(self):
        """Semi-ángulo vertical del cuadro, en radianes.

        Sirve para saber a qué distancia mínima un objeto en el piso se sale del
        cuadro por abajo: ``d_min = altura_de_vuelo / tan(semi_fov)``.
        """
        return math.atan2(self.cy, self.fy)


def intrinsics_from_hfov(width, height, hfov_deg):
    """Intrínsecos de una cámara ideal a partir de su FOV horizontal.

    Es lo que declara `settings.json` de Cosys-AirSim (`FOV_Degrees`), que es el
    FOV **horizontal**. Con 640x360 y 90° da fx = fy = 320: el número que
    aparece en toda la documentación de este paquete.
    """
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return Intrinsics(fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0,
                      width=width, height=height)


def intrinsics_from_k(k, width=0, height=0):
    """Intrínsecos desde la matriz K de un sensor_msgs/CameraInfo."""
    return Intrinsics(fx=float(k[0]), fy=float(k[4]),
                      cx=float(k[2]), cy=float(k[5]),
                      width=width, height=height)


# ----------------------------------------------------------------------
# Cuaterniones
# ----------------------------------------------------------------------
def rotation_from_quaternion(q):
    """Matriz de rotación NED<-FRD desde el cuaternión de PX4.

    `px4_msgs/VehicleAttitude.q` viene como ``[w, x, y, z]`` y representa la
    rotación **del cuerpo FRD al mundo NED**, así que ``R @ v_frd == v_ned``,
    que es el sentido que necesitamos.
    """
    w, x, y, z = (float(v) for v in q)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-9:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)),
        (2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)),
    )


def quaternion_from_yaw(yaw):
    """Cuaternión de una actitud nivelada con sólo yaw.

    Es el reemplazo cuando no hay `/fmu/out/vehicle_attitude` y lo único
    disponible es el `heading` de `VehicleLocalPosition`. Vale mientras el dron
    esté quieto o casi: a 2 m/s cabecea unos grados, y 5° de pitch a 10 m son
    0,87 m de error vertical en el objetivo.
    """
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def _matvec(r, v):
    return (r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
            r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
            r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2])


def _matvec_t(r, v):
    """R^T @ v, o sea la rotación inversa (R es ortonormal)."""
    return (r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2],
            r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2],
            r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2])


# ----------------------------------------------------------------------
# Cambios de marco
# ----------------------------------------------------------------------
def optical_to_frd(point):
    """(X derecha, Y abajo, Z adelante) -> (X adelante, Y derecha, Z abajo)."""
    x, y, z = point
    return (z, x, y)


def frd_to_optical(point):
    """Inversa de `optical_to_frd`."""
    x, y, z = point
    return (y, z, x)


# ----------------------------------------------------------------------
# Desproyección: caja 2D -> mundo
# ----------------------------------------------------------------------
def camera_point_from_bbox(u, v, h_px, intrinsics, real_height):
    """Punto en el marco óptico de un objeto de altura conocida.

    `u`, `v` son el centro de la caja en píxeles y `h_px` su alto. Devuelve
    ``(X, Y, Z)`` en metros.

    `Z` es la profundidad **sobre el eje óptico**, no el largo del rayo. Por eso
    no hace falta normalizar nada: las otras dos componentes salen de la misma
    semejanza de triángulos y el punto queda exacto.
    """
    if h_px <= 0.0 or not intrinsics.valid:
        return None
    z = intrinsics.fy * real_height / float(h_px)
    x = (u - intrinsics.cx) * z / intrinsics.fx
    y = (v - intrinsics.cy) * z / intrinsics.fy
    return (x, y, z)


def target_ned_from_bbox(u, v, h_px, intrinsics, real_height,
                         position_ned, quaternion,
                         camera_offset_frd=DEFAULT_CAMERA_OFFSET_FRD):
    """Posición NED de un objeto visto en una caja 2D.

    Devuelve ``(point_ned, range_m)`` o ``None`` si la caja no da una distancia
    utilizable. `range_m` es la distancia 3D real desde el dron, o sea el módulo
    del vector, no la profundidad óptica.
    """
    point_opt = camera_point_from_bbox(u, v, h_px, intrinsics, real_height)
    if point_opt is None:
        return None

    point_frd = optical_to_frd(point_opt)
    offset = (point_frd[0] + camera_offset_frd[0],
              point_frd[1] + camera_offset_frd[1],
              point_frd[2] + camera_offset_frd[2])

    delta_ned = _matvec(rotation_from_quaternion(quaternion), offset)
    point_ned = (position_ned[0] + delta_ned[0],
                 position_ned[1] + delta_ned[1],
                 position_ned[2] + delta_ned[2])
    range_m = math.sqrt(delta_ned[0] ** 2 + delta_ned[1] ** 2 + delta_ned[2] ** 2)
    return point_ned, range_m


# ----------------------------------------------------------------------
# Proyección: mundo -> caja 2D  (la inversa, para tests)
# ----------------------------------------------------------------------
def ned_to_pixel(point_ned, intrinsics, real_height, position_ned, quaternion,
                 camera_offset_frd=DEFAULT_CAMERA_OFFSET_FRD):
    """Dónde caería en la imagen un objeto que está en `point_ned`.

    Devuelve ``(u, v, h_px)`` o ``None`` si el objeto está detrás de la cámara.
    No recorta contra los bordes del cuadro: eso lo decide quien llama, que es
    el que sabe si le interesa una caja parcialmente afuera.

    Existe para cerrar el lazo en los tests: ``ned_to_pixel(target_ned_from_bbox(x)) == x``
    es lo que caza un error de signo en el swap de ejes óptico<->FRD.
    """
    if not intrinsics.valid:
        return None

    delta_ned = (point_ned[0] - position_ned[0],
                 point_ned[1] - position_ned[1],
                 point_ned[2] - position_ned[2])
    point_frd = _matvec_t(rotation_from_quaternion(quaternion), delta_ned)
    point_frd = (point_frd[0] - camera_offset_frd[0],
                 point_frd[1] - camera_offset_frd[1],
                 point_frd[2] - camera_offset_frd[2])

    x, y, z = frd_to_optical(point_frd)
    if z <= 1e-3:                      # detrás de la cámara (o encima)
        return None

    u = intrinsics.fx * x / z + intrinsics.cx
    v = intrinsics.fy * y / z + intrinsics.cy
    h_px = intrinsics.fy * real_height / z
    return (u, v, h_px)
