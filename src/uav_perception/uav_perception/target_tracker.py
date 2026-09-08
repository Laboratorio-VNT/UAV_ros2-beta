#!/usr/bin/env python3
"""Convierte las cajas 2D de YOLO en objetivos con posición en el mundo.

Toma `/yolo/detections` (píxeles), le cruza los intrínsecos de la cámara y la
pose de PX4, y publica pistas persistentes en coordenadas NED locales — el mismo
marco en el que vuela `mission_node`, así que no hay TF de por medio:

    /yolo/detections                 vision_msgs/Detection2DArray  (píxeles)
    /camera_info                     sensor_msgs/CameraInfo
    /fmu/out/vehicle_local_position  px4_msgs/VehicleLocalPosition
    /fmu/out/vehicle_attitude        px4_msgs/VehicleAttitude
            │
            ▼
    /tracking/targets                uav_msgs/TargetArray          (NED)

Las pistas **se recuerdan** `forget_timeout` segundos después de que el objetivo
sale del cuadro. Eso es el punto de todo el nodo: sin memoria, `mission_node` no
podría saber que ya inspeccionó a alguien y volvería a orbitarlo para siempre.

La distancia sale del alto de la caja contra la altura real del objeto (modelo
pinhole, ver projection.py). Es una estimación, no una medición: la tabla
`class_names`/`class_heights` es también la **lista blanca**, porque una clase sin
altura conocida produciría un punto 3D plausible pero falso, que es el peor modo
de falla posible.

    ros2 launch uav_perception tracker.launch.py
    ros2 topic echo /tracking/targets
"""

import math
from collections import deque

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2DArray

from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from uav_msgs.msg import Target, TargetArray

from uav_perception.projection import (
    DEFAULT_CAMERA_OFFSET_FRD,
    Intrinsics,
    intrinsics_from_k,
    target_ned_from_bbox,
)


class Track:
    """Una pista: un objetivo del que venimos acumulando observaciones.

    La posición se suaviza con una media exponencial. El alpha va bajo a
    propósito: el rango estimado por altura de caja tiene un error del orden del
    10%, así que una sola observación no debería mover la pista de golpe.
    """

    def __init__(self, track_id, class_id, position, score, stamp):
        self.id = track_id
        self.class_id = class_id
        self.position = position
        self.score = score
        self.hits = 1
        self.last_seen = stamp
        self.visible = True
        self._residuals = deque(maxlen=10)

    def update(self, position, score, stamp, alpha):
        residual = math.dist(position, self.position)
        self._residuals.append(residual)
        self.position = tuple(
            (1.0 - alpha) * old + alpha * new
            for old, new in zip(self.position, position))
        self.score = score
        self.hits += 1
        self.last_seen = stamp
        self.visible = True

    @property
    def stddev(self):
        """Dispersión de las últimas observaciones respecto de la pista.

        Es la señal para que `mission_node` decida si la pista es lo bastante
        firme como para volar hacia ella. Con una sola observación no hay
        dispersión que medir, así que se devuelve NaN y no un cero engañoso.
        """
        if len(self._residuals) < 2:
            return float('nan')
        mean = sum(self._residuals) / len(self._residuals)
        var = sum((r - mean) ** 2 for r in self._residuals) / len(self._residuals)
        return math.sqrt(var)


class TargetTracker(Node):

    def __init__(self):
        super().__init__('target_tracker')

        self._declare_params()

        self._class_heights = self._load_class_heights()
        self._intrinsics = self._fallback_intrinsics()
        self._intrinsics_from_camera_info = False
        self._camera_offset = tuple(self.get_parameter('camera.offset_frd').value)

        # Buffer de poses para desproyectar en el instante en que se sacó la
        # foto y no "ahora": la inferencia de YOLO tarda 30-150 ms, y con el
        # dron girando a 20 °/s eso son hasta 3° de yaw viejo, que a 9 m son
        # 0,5 m de error lateral. Suficiente para partir una persona en dos
        # pistas durante un giro de búsqueda.
        self._pose_buffer = deque(maxlen=200)

        # Todo lo que entra por /fmu/out/* va BEST_EFFORT: PX4 publica así y un
        # suscriptor RELIABLE no matchea — el tópico existe y no llega nada
        # nunca. Lo mismo para /camera_info, que según el bridge puede venir de
        # cualquiera de las dos formas: un suscriptor BEST_EFFORT acepta ambas.
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub_targets = self.create_publisher(TargetArray, '/tracking/targets', 10)

        self.create_subscription(
            Detection2DArray, self.get_parameter('detections_topic').value,
            self._on_detections, px4_qos)
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self._on_camera_info, px4_qos)
        # _v1: VehicleLocalPosition tiene MESSAGE_VERSION=1 en px4_msgs, y el
        # bridge uXRCE-DDS publica bajo <tópico>_v<MESSAGE_VERSION> apenas
        # esa versión es mayor a 0 — sin el sufijo el tópico no se publica
        # nunca, mismo detalle que mission_node.py.
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self._on_attitude, px4_qos)

        self._tracks = []
        self._next_id = 0
        self._position = None
        self._quaternion = None
        self._stale_stamp_warned = False
        self._no_pose_warned = False

        period = 1.0 / max(self.get_parameter('publish_rate_hz').value, 0.1)
        self.create_timer(period, self._publish_targets)
        # 50 Hz: bastante más rápido que la cámara (10 Hz) o el giro de
        # búsqueda, así que no le resta resolución temporal al buffer de
        # poses -- ver el porqué en el docstring de _buffer_pose.
        self.create_timer(0.02, self._buffer_pose)

        classes = ', '.join(f'{name} {height:.2f} m'
                            for name, height in self._class_heights.items())
        self.get_logger().info(
            f'target_tracker listo. Clases que puede ubicar: {classes}. '
            'Cualquier otra clase se descarta (sin altura no hay distancia).')

    # ------------------------------------------------------------------
    # Parámetros
    # ------------------------------------------------------------------
    def _declare_params(self):
        self.declare_parameter('detections_topic', '/yolo/detections')
        self.declare_parameter('camera_info_topic', '/camera_info')
        self.declare_parameter('publish_rate_hz', 10.0)

        # Tabla clase -> altura real en metros, como dos listas paralelas (mismo
        # patrón que avoid.range_topics / avoid.range_bearings_deg). Es también
        # la lista blanca: una clase que no esté acá se descarta.
        self.declare_parameter('class_names', ['person'])
        self.declare_parameter('class_heights', [1.70])

        # Intrínsecos de respaldo, por si /camera_info no llega (rosbag,
        # fake_px4, o un bridge que lo publica una sola vez). Los defaults son
        # los de settings.json: 640x360 con FOV horizontal de 90° -> fx=fy=320.
        self.declare_parameter('camera.fx', 320.0)
        self.declare_parameter('camera.fy', 320.0)
        self.declare_parameter('camera.cx', 320.0)
        self.declare_parameter('camera.cy', 180.0)
        self.declare_parameter('camera.width', 640)
        self.declare_parameter('camera.height', 360)
        self.declare_parameter('camera.offset_frd', list(DEFAULT_CAMERA_OFFSET_FRD))
        self.declare_parameter('camera.mismatch_warn_frac', 0.05)

        # Filtros de admisión de cada detección
        self.declare_parameter('min_bbox_px', 30.0)
        self.declare_parameter('edge_margin_px', 4.0)
        self.declare_parameter('min_score', 0.4)

        # Asociación y ciclo de vida de las pistas
        self.declare_parameter('assoc_bearing_deg', 5.0)
        self.declare_parameter('assoc_range_frac', 0.35)
        self.declare_parameter('ema_alpha', 0.25)
        self.declare_parameter('min_hits', 5)
        self.declare_parameter('forget_timeout', 180.0)
        self.declare_parameter('visible_timeout', 0.5)
        self.declare_parameter('pose_max_age', 0.25)

    def _list_param(self, name):
        """Parámetro de tipo lista, tolerando la lista vacía.

        Una lista vacía llega como override SIN TIPO y deja el parámetro sin
        inicializar, así que `get_parameter()` levanta en vez de devolver [].
        Misma trampa que documenta docs/yolo-deteccion.md para `classes`.
        """
        try:
            return list(self.get_parameter(name).value or [])
        except ParameterUninitializedException:
            return []

    def _load_class_heights(self):
        names = self._list_param('class_names')
        heights = self._list_param('class_heights')
        if not names:
            self.get_logger().error(
                'class_names está vacío: sin tabla de alturas no se puede ubicar nada. '
                'Se usa sólo "person" a 1.70 m')
            return {'person': 1.70}
        if len(names) != len(heights):
            self.get_logger().error(
                f'class_names ({len(names)}) y class_heights ({len(heights)}) tienen '
                'distinto largo: se usa sólo "person" a 1.70 m')
            return {'person': 1.70}
        return {str(n): float(h) for n, h in zip(names, heights) if float(h) > 0.0}

    def _fallback_intrinsics(self):
        return Intrinsics(
            fx=float(self.get_parameter('camera.fx').value),
            fy=float(self.get_parameter('camera.fy').value),
            cx=float(self.get_parameter('camera.cx').value),
            cy=float(self.get_parameter('camera.cy').value),
            width=int(self.get_parameter('camera.width').value),
            height=int(self.get_parameter('camera.height').value))

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_camera_info(self, msg: CameraInfo):
        received = intrinsics_from_k(msg.k, msg.width, msg.height)
        if not received.valid:
            return

        # Si los intrínsecos reales no coinciden con los parámetros, casi
        # siempre significa que alguien cambió FOV_Degrees en el settings.json
        # del lado de Windows. Sin este aviso, todas las distancias se escalan
        # en silencio y el dron orbita a un radio equivocado sin ningún error.
        if not self._intrinsics_from_camera_info:
            expected = self._fallback_intrinsics()
            tolerance = self.get_parameter('camera.mismatch_warn_frac').value
            if abs(received.fx - expected.fx) > tolerance * expected.fx:
                self.get_logger().warn(
                    f'/camera_info trae fx={received.fx:.1f} pero el parámetro dice '
                    f'{expected.fx:.1f}. Se usa el de /camera_info, pero revisá '
                    'FOV_Degrees en settings.json: todas las distancias dependen de esto.')
            self.get_logger().info(
                f'intrínsecos desde /camera_info: fx={received.fx:.1f} fy={received.fy:.1f} '
                f'cx={received.cx:.1f} cy={received.cy:.1f} ({received.width}x{received.height})')

        self._intrinsics = received
        self._intrinsics_from_camera_info = True

    def _on_local_position(self, msg: VehicleLocalPosition):
        if not (msg.xy_valid and msg.z_valid):
            return
        self._position = (float(msg.x), float(msg.y), float(msg.z))

    def _on_attitude(self, msg: VehicleAttitude):
        self._quaternion = tuple(float(v) for v in msg.q)

    def _buffer_pose(self):
        """Foto combinada de posición+actitud, sellada con el reloj del nodo.

        A propósito NO se llama desde `_on_local_position`/`_on_attitude`
        directamente. Posición y actitud son dos mensajes ROS2 separados: si
        cada callback agregara su propia entrada, una detección podría caer
        justo entre los dos (posición ya actualizada, actitud todavía vieja,
        o al revés) — una pose que el dron nunca tuvo de verdad. Un timer
        periódico (ver `__init__`) llama a esto en cambio: para cuando
        dispara, los callbacks que hayan llegado en el intervalo ya corrieron
        los dos, así que la foto siempre refleja un instante consistente.

        Se usa el reloj del nodo y no el `timestamp` de PX4 porque las
        detecciones vienen selladas con el header de la imagen, que lo pone el
        bridge en tiempo ROS. Mezclar las dos épocas daría una búsqueda siempre
        fallida.
        """
        if self._position is None or self._quaternion is None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self._pose_buffer.append((now, self._position, self._quaternion))

    def _pose_at(self, stamp):
        """Pose más cercana en el tiempo a `stamp`, o la última si no hay nada.

        Devuelve `(position, quaternion, exacta)`. `exacta` es False cuando hubo
        que caer a la pose más reciente, que es lo que pasa si el bridge sella
        las imágenes con otra época (o con cero).
        """
        if not self._pose_buffer:
            return None
        if stamp <= 0.0:
            _, position, quaternion = self._pose_buffer[-1]
            return position, quaternion, False

        best = min(self._pose_buffer, key=lambda entry: abs(entry[0] - stamp))
        fresh = abs(best[0] - stamp) <= self.get_parameter('pose_max_age').value
        if not fresh:
            _, position, quaternion = self._pose_buffer[-1]
            return position, quaternion, False
        return best[1], best[2], True

    def _on_detections(self, msg: Detection2DArray):
        if not self._intrinsics.valid:
            return

        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        pose = self._pose_at(stamp)
        if pose is None:
            if not self._no_pose_warned:
                self.get_logger().warn(
                    'llegan detecciones pero todavía no hay pose de PX4: '
                    'no se puede ubicar nada en el mundo')
                self._no_pose_warned = True
            return
        position, quaternion, exact = pose
        if not exact and not self._stale_stamp_warned:
            self.get_logger().warn(
                'el sello de tiempo de las detecciones no cae dentro del buffer de poses: '
                'se usa la pose más reciente. Con el dron girando esto corre los objetivos.')
            self._stale_stamp_warned = True

        now = self.get_clock().now().nanoseconds / 1e9
        for detection in msg.detections:
            observation = self._locate(detection, position, quaternion)
            if observation is not None:
                self._associate(observation, now)

        self._expire(now)

    # ------------------------------------------------------------------
    # Desproyección
    # ------------------------------------------------------------------
    def _locate(self, detection, position, quaternion):
        """Pasa una detección a `(class_id, score, point_ned)`, o None si no sirve."""
        class_id, score = self._best_hypothesis(detection)
        if class_id is None or score < self.get_parameter('min_score').value:
            return None

        real_height = self._class_heights.get(class_id)
        if real_height is None:
            return None            # sin altura conocida no hay distancia posible

        bbox = detection.bbox
        h_px = float(bbox.size_y)
        w_px = float(bbox.size_x)
        u = float(bbox.center.position.x)
        v = float(bbox.center.position.y)

        # Una caja chica hace ruido y no distancia: dZ/dh = Z/h, así que con 20
        # px de alto cada píxel vale más de un metro.
        if h_px < self.get_parameter('min_bbox_px').value:
            return None

        # Una caja truncada por el borde tiene el alto recortado, y como el
        # rango es inversamente proporcional al alto, sale SOBREestimado: el
        # dron creería que el objetivo está más lejos y se le acercaría de más.
        if self._touches_edge(u, v, w_px, h_px):
            return None

        located = target_ned_from_bbox(
            u, v, h_px, self._intrinsics, real_height,
            position, quaternion, self._camera_offset)
        if located is None:
            return None
        point_ned, _range = located
        return class_id, score, point_ned

    @staticmethod
    def _best_hypothesis(detection):
        """Clase y score de la hipótesis más probable de una detección."""
        if detection.results:
            best = max(detection.results, key=lambda r: r.hypothesis.score)
            return best.hypothesis.class_id, float(best.hypothesis.score)
        if detection.id:
            return detection.id, 1.0
        return None, 0.0

    def _touches_edge(self, u, v, w_px, h_px):
        margin = self.get_parameter('edge_margin_px').value
        width, height = self._intrinsics.width, self._intrinsics.height
        if width <= 0 or height <= 0:
            return False
        return (u - w_px / 2.0 <= margin or v - h_px / 2.0 <= margin
                or u + w_px / 2.0 >= width - margin
                or v + h_px / 2.0 >= height - margin)

    # ------------------------------------------------------------------
    # Asociación
    # ------------------------------------------------------------------
    def _associate(self, observation, now):
        """Suma la observación a una pista existente, o abre una nueva.

        El portón es anisótropo a propósito. El error de esta cámara no es
        redondo: el rumbo es muy bueno (2 px son 0,36°) y el rango es malo (±10%
        de la altura asumida). Un radio único lo bastante grande como para no
        partir a una persona en dos pistas termina fusionando dos personas
        separadas tres metros.
        """
        class_id, score, point = observation
        if self._position is None:
            return

        bearing_gate = math.radians(self.get_parameter('assoc_bearing_deg').value)
        range_gate_frac = self.get_parameter('assoc_range_frac').value

        obs_bearing = self._bearing_to(point)
        obs_range = math.dist(self._position, point)

        best, best_error = None, None
        for track in self._tracks:
            if track.class_id != class_id:
                continue
            delta_bearing = abs(_wrap_pi(self._bearing_to(track.position) - obs_bearing))
            if delta_bearing > bearing_gate:
                continue
            track_range = math.dist(self._position, track.position)
            if abs(track_range - obs_range) > range_gate_frac * max(obs_range, 1.0):
                continue
            if best_error is None or delta_bearing < best_error:
                best, best_error = track, delta_bearing

        if best is None:
            self._tracks.append(Track(self._next_id, class_id, point, score, now))
            self.get_logger().info(
                f'objetivo nuevo #{self._next_id} ({class_id}) a '
                f'{obs_range:.1f} m, rumbo {math.degrees(obs_bearing):+.0f}°')
            self._next_id += 1
        else:
            best.update(point, score, now, self.get_parameter('ema_alpha').value)

    def _bearing_to(self, point):
        return math.atan2(point[1] - self._position[1], point[0] - self._position[0])

    def _expire(self, now):
        timeout = self.get_parameter('forget_timeout').value
        visible_timeout = self.get_parameter('visible_timeout').value
        alive = []
        for track in self._tracks:
            age = now - track.last_seen
            if age > timeout:
                self.get_logger().info(
                    f'se olvida el objetivo #{track.id} ({track.class_id}): '
                    f'{age:.0f} s sin verlo')
                continue
            track.visible = age <= visible_timeout
            alive.append(track)
        self._tracks = alive

    # ------------------------------------------------------------------
    # Publicación
    # ------------------------------------------------------------------
    def _publish_targets(self):
        now = self.get_clock().now()
        self._expire(now.nanoseconds / 1e9)

        msg = TargetArray()
        msg.header.stamp = now.to_msg()
        # No es 'odom': en ROS ese frame implica ENU/FLU, y acá todo es NED.
        msg.header.frame_id = 'px4_local_ned'

        min_hits = self.get_parameter('min_hits').value
        for track in self._tracks:
            if track.hits < min_hits:
                continue
            target = Target()
            target.id = track.id
            target.class_id = track.class_id
            target.score = float(track.score)
            target.position.x = float(track.position[0])
            target.position.y = float(track.position[1])
            target.position.z = float(track.position[2])
            if self._position is not None:
                target.range = float(math.dist(self._position, track.position))
                target.bearing_ned = float(self._bearing_to(track.position))
            target.position_stddev = float(track.stddev)
            target.visible = track.visible
            target.hits = min(track.hits, 65535)
            target.last_seen = Time(seconds=track.last_seen).to_msg()
            msg.targets.append(target)

        self.pub_targets.publish(msg)


def _wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = TargetTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
