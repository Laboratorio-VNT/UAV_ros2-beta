#!/usr/bin/env python3
"""PX4 + Unreal de mentira, para probar `mission_node` sin levantar nada.

No forma parte del vuelo real: es una herramienta de prueba. Simula lo mínimo
que `mission_node` necesita para creer que está volando:

- un dron que persigue el setpoint de posición con velocidad limitada,
- las respuestas de PX4 a ARM y DO_SET_MODE,
- sensores `Range` haciendo ray-cast contra una pared recta,
- una cámara con objetivos parados en el mapa, que publica `/yolo/detections`
  como si YOLO los estuviera viendo.

Sirve para verificar una misión (el esquive y también la inspección orbital) en
segundos, sin Unreal, sin GPU y sin riesgo. Lo que **no** simula es la física
real, la latencia del uXRCE-DDS ni los preflight checks de PX4: que una misión
ande acá no garantiza que ande en la simulación completa, pero que se rompa acá
es garantía de que se va a romper allá.

    ros2 run uav_mission fake_px4
    ros2 run uav_mission mission_node --ros-args --params-file mi_mision.yaml
    ros2 service call /mission/start std_srvs/srv/Trigger

Para probar la inspección, con dos objetivos parados:

    ros2 run uav_mission fake_px4 --ros-args -p targets:="[14.0, 0.0, -0.85]"
    ros2 run uav_perception target_tracker
    ros2 launch uav_mission mission.launch.py
    ros2 service call /mission/inspect std_srvs/srv/Trigger

Nota sobre la proyección: la cámara de acá calcula el pasaje mundo->píxel por su
cuenta, sin importar `uav_perception.projection`, aunque sea la operación
inversa exacta. Es duplicación a propósito. Si el sensor falso y el consumidor
compartieran el código, un error de signo en el intercambio de ejes óptico<->FRD
se cancelaría solo y esta prueba pasaría con el sistema real roto — justo la
clase de bug que este nodo existe para cazar.
"""

import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Range
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from uav_msgs.msg import MissionStatus


class FakePX4(Node):

    def __init__(self):
        super().__init__('fake_px4')

        # Pared: segmento recto en `wall_north`, entre `wall_east_min` y
        # `wall_east_max`. Los valores por defecto dejan una salida por el este.
        self.declare_parameter('wall_north', 20.0)
        self.declare_parameter('wall_east_min', -30.0)
        self.declare_parameter('wall_east_max', 5.0)
        self.declare_parameter('max_range', 25.0)
        self.declare_parameter('vehicle_speed', 3.0)
        self.declare_parameter('sensor_names', ['front', 'front_left', 'front_right', 'left', 'right'])
        self.declare_parameter('sensor_bearings_deg', [0.0, -30.0, 30.0, -90.0, 90.0])

        # Objetivos parados en el mapa, como lista plana [n, e, d, n, e, d, ...].
        # La d es la del CENTRO del objeto: una persona de 1.70 m parada en el
        # piso tiene el centro a 0.85 m sobre el suelo, o sea d = -0.85.
        #
        # El tipo va explícito porque `targets:="[]"` (que es lo natural para
        # decir "sin objetivos") llega como override SIN TIPO: rclpy deja el
        # parámetro declarado pero no inicializado y `get_parameter()` levanta
        # ParameterUninitializedException. Es la misma trampa documentada para
        # `classes` en docs/yolo-deteccion.md.
        self.declare_parameter(
            'targets', [12.0, 0.0, -0.85, 0.0, 14.0, -0.85],
            ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE_ARRAY))
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('target_height', 1.70)
        self.declare_parameter('target_aspect', 0.40)   # ancho/alto de la caja
        self.declare_parameter('camera_hfov_deg', 90.0)
        self.declare_parameter('camera_width', 640)
        self.declare_parameter('camera_height', 360)
        self.declare_parameter('camera_offset_frd', [0.30, 0.0, -0.10])
        self.declare_parameter('detection_rate_hz', 10.0)

        self.wall_n = self.get_parameter('wall_north').value
        self.wall_e_min = self.get_parameter('wall_east_min').value
        self.wall_e_max = self.get_parameter('wall_east_max').value
        self.max_range = self.get_parameter('max_range').value
        self.speed = self.get_parameter('vehicle_speed').value
        self.sensors = list(zip(self.get_parameter('sensor_names').value,
                                self.get_parameter('sensor_bearings_deg').value))

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        # _v1: el firmware real (PX4 v1.17.0) versiona estos dos mensajes
        # (MESSAGE_VERSION en el .msg de px4_msgs) y el bridge uXRCE-DDS los
        # publica con el sufijo. fake_px4 tiene que imitar el nombre real del
        # tópico o esta prueba pasaría aunque mission_node estuviera
        # suscripto al nombre viejo sin sufijo — justo el bug que este mismo
        # desajuste causó en la simulación real.
        self.pub_pos = self.create_publisher(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', qos)
        self.pub_status = self.create_publisher(
            VehicleStatus, '/fmu/out/vehicle_status_v1', qos)
        self.pub_attitude = self.create_publisher(
            VehicleAttitude, '/fmu/out/vehicle_attitude', qos)
        self.range_pubs = {
            name: self.create_publisher(Range, f'/airsim_node/PX4/distance/{name}', 10)
            for name, _ in self.sensors
        }
        self.pub_detections = self.create_publisher(Detection2DArray, '/yolo/detections', 10)
        self.pub_camera_info = self.create_publisher(CameraInfo, '/camera_info', qos)

        self.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                                 self._on_setpoint, 10)
        self.create_subscription(VehicleCommand, '/fmu/in/vehicle_command',
                                 self._on_command, 10)
        self.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode',
                                 lambda msg: None, 10)
        self.create_subscription(MissionStatus, '/mission/status', self._on_mission, 10)

        self.position = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.armed = False
        self.offboard = False
        self.landing = False
        self.setpoint = None
        self.last_state = None
        self.dt = 0.05
        self.create_timer(self.dt, self._step)

        # --- Cámara de mentira ---
        try:
            flat = list(self.get_parameter('targets').value or [])
        except ParameterUninitializedException:
            flat = []          # `targets:="[]"`: sin objetivos, sólo la pared
        self.targets = [tuple(float(v) for v in flat[i:i + 3])
                        for i in range(0, len(flat) - 2, 3)]
        self.cam_width = int(self.get_parameter('camera_width').value)
        self.cam_height = int(self.get_parameter('camera_height').value)
        # FOV_Degrees de settings.json es el HORIZONTAL: 640 y 90° dan fx=320.
        self.cam_f = (self.cam_width / 2.0) / math.tan(
            math.radians(self.get_parameter('camera_hfov_deg').value) / 2.0)
        self.cam_cx = self.cam_width / 2.0
        self.cam_cy = self.cam_height / 2.0
        self.cam_offset = tuple(self.get_parameter('camera_offset_frd').value)
        self.target_height = self.get_parameter('target_height').value
        self.target_class = self.get_parameter('target_class').value
        self.target_aspect = self.get_parameter('target_aspect').value

        rate = max(self.get_parameter('detection_rate_hz').value, 0.1)
        self.create_timer(1.0 / rate, self._publish_detections)

        self.get_logger().info(
            f'fake_px4: pared en norte={self.wall_n} m, este {self.wall_e_min}..{self.wall_e_max}')
        for index, target in enumerate(self.targets):
            self.get_logger().info(
                f'  objetivo {index} ({self.target_class}): '
                f'N={target[0]:.1f} E={target[1]:.1f} alt={-target[2]:.2f}')

    def _raycast(self, bearing):
        delta_n, delta_e = math.cos(bearing), math.sin(bearing)
        if abs(delta_n) < 1e-9:
            return self.max_range
        t = (self.wall_n - self.position[0]) / delta_n
        if t <= 0:
            return self.max_range
        hit_east = self.position[1] + t * delta_e
        if not (self.wall_e_min <= hit_east <= self.wall_e_max):
            return self.max_range
        return min(math.hypot(self.wall_n - self.position[0],
                              hit_east - self.position[1]), self.max_range)

    def _on_command(self, msg: VehicleCommand):
        if msg.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE and msg.param2 == 6.0:
            self.offboard = True
        elif msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and msg.param1 == 1.0:
            self.armed = True
        elif msg.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            if not self.landing:
                self.get_logger().info(
                    f'LAND en N={self.position[0]:.1f} E={self.position[1]:.1f}')
            self.landing = True
            self.offboard = False

    def _on_setpoint(self, msg: TrajectorySetpoint):
        self.setpoint = (float(msg.position[0]), float(msg.position[1]), float(msg.position[2]))
        if not math.isnan(msg.yaw):
            self.yaw = float(msg.yaw)

    def _on_mission(self, msg: MissionStatus):
        if msg.state_name != self.last_state:
            self.get_logger().info(
                f'[{msg.state_name}] wp={msg.waypoint_index} '
                f'N={self.position[0]:.1f} E={self.position[1]:.1f} alt={msg.altitude:.1f} '
                f'obstáculo={msg.obstacle_distance:.1f} :: {msg.message}')
            self.last_state = msg.state_name

    def _step(self):
        if self.setpoint and self.armed and not self.landing:
            for axis in range(3):
                error = self.setpoint[axis] - self.position[axis]
                step = max(-self.speed * self.dt, min(self.speed * self.dt, error))
                self.velocity[axis] = step / self.dt
                self.position[axis] += step
        elif self.landing:
            self.position[2] = min(0.0, self.position[2] + 1.0 * self.dt)
            if self.position[2] >= -0.05:
                self.armed = False

        stamp_us = int(self.get_clock().now().nanoseconds / 1000)

        pos = VehicleLocalPosition()
        pos.timestamp = stamp_us
        pos.xy_valid = pos.z_valid = pos.v_xy_valid = pos.v_z_valid = True
        pos.x, pos.y, pos.z = self.position
        pos.vx, pos.vy, pos.vz = self.velocity
        pos.heading = self.yaw
        self.pub_pos.publish(pos)

        status = VehicleStatus()
        status.timestamp = stamp_us
        status.arming_state = (VehicleStatus.ARMING_STATE_ARMED if self.armed
                               else VehicleStatus.ARMING_STATE_DISARMED)
        status.nav_state = (VehicleStatus.NAVIGATION_STATE_OFFBOARD if self.offboard
                            else VehicleStatus.NAVIGATION_STATE_AUTO_LAND if self.landing
                            else VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)
        self.pub_status.publish(status)

        # El dron de mentira vuela siempre nivelado, así que la actitud es sólo
        # yaw. Alcanza para el tracker, que necesita la rotación completa.
        attitude = VehicleAttitude()
        attitude.timestamp = stamp_us
        attitude.q = [math.cos(self.yaw / 2.0), 0.0, 0.0, math.sin(self.yaw / 2.0)]
        self.pub_attitude.publish(attitude)

        for name, bearing_deg in self.sensors:
            rng = Range()
            rng.header.stamp = self.get_clock().now().to_msg()
            rng.min_range, rng.max_range = 0.2, self.max_range
            rng.range = self._raycast(self.yaw + math.radians(bearing_deg))
            self.range_pubs[name].publish(rng)

    # ------------------------------------------------------------------
    # Cámara de mentira
    # ------------------------------------------------------------------
    def _project(self, target_ned):
        """Dónde cae un objetivo en la imagen. Devuelve (u, v, alto_px) o None.

        Proyección escrita a mano y no importada de `uav_perception.projection`:
        ver la nota del docstring del módulo. El dron vuela nivelado, así que la
        rotación mundo->cuerpo es sólo el yaw.
        """
        delta_n = target_ned[0] - self.position[0]
        delta_e = target_ned[1] - self.position[1]
        delta_d = target_ned[2] - self.position[2]

        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        forward = cos_yaw * delta_n + sin_yaw * delta_e     # X del cuerpo (FRD)
        right = -sin_yaw * delta_n + cos_yaw * delta_e      # Y del cuerpo
        down = delta_d                                      # Z del cuerpo

        forward -= self.cam_offset[0]
        right -= self.cam_offset[1]
        down -= self.cam_offset[2]

        if forward <= 1e-3:
            return None                                     # detrás de la cámara

        u = self.cam_f * right / forward + self.cam_cx
        v = self.cam_f * down / forward + self.cam_cy
        h_px = self.cam_f * self.target_height / forward
        return u, v, h_px

    def _publish_detections(self):
        stamp = self.get_clock().now().to_msg()

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = 'camera'
        info.width, info.height = self.cam_width, self.cam_height
        info.k = [self.cam_f, 0.0, self.cam_cx,
                  0.0, self.cam_f, self.cam_cy,
                  0.0, 0.0, 1.0]
        self.pub_camera_info.publish(info)

        out = Detection2DArray()
        out.header.stamp = stamp
        out.header.frame_id = 'camera'

        for target in self.targets:
            projected = self._project(target)
            if projected is None:
                continue
            u, v, h_px = projected
            w_px = h_px * self.target_aspect

            # Se recorta la caja contra el cuadro, igual que haría un detector
            # de verdad. Es lo que hace que el filtro de cajas truncadas del
            # tracker se ejercite en serio en vez de recibir siempre cajas
            # perfectas que nunca tocan el borde.
            x1 = max(0.0, u - w_px / 2.0)
            y1 = max(0.0, v - h_px / 2.0)
            x2 = min(float(self.cam_width), u + w_px / 2.0)
            y2 = min(float(self.cam_height), v + h_px / 2.0)
            if x2 - x1 <= 1.0 or y2 - y1 <= 1.0:
                continue

            detection = Detection2D()
            detection.header = out.header
            detection.id = self.target_class

            bbox = BoundingBox2D()
            bbox.center.position.x = (x1 + x2) / 2.0
            bbox.center.position.y = (y1 + y2) / 2.0
            bbox.center.theta = 0.0
            bbox.size_x = x2 - x1
            bbox.size_y = y2 - y1
            detection.bbox = bbox

            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = self.target_class
            hypothesis.hypothesis.score = 0.9
            detection.results.append(hypothesis)

            out.detections.append(detection)

        self.pub_detections.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FakePX4()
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
