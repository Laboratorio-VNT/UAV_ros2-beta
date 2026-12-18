#!/usr/bin/env python3
"""Nodo de misión autónoma sobre PX4 offboard, con esquive de obstáculos.

Vuela una lista de waypoints en el marco local NED de PX4 (el origen es donde
arrancó el EKF, o sea el punto de despegue). El vuelo no arranca solo: hay que
llamar a `/mission/start`. En cualquier momento se puede pausar, reanudar,
cancelar (vuelve al despegue y aterriza) o abortar (aterriza donde está).

    ros2 service call /mission/start  std_srvs/srv/Trigger
    ros2 service call /mission/pause  std_srvs/srv/Trigger
    ros2 service call /mission/resume std_srvs/srv/Trigger
    ros2 service call /mission/cancel std_srvs/srv/Trigger
    ros2 service call /mission/abort  std_srvs/srv/Trigger

El progreso sale por `/mission/status` (uav_msgs/MissionStatus), pensado para
graficar en Foxglove.

Sobre el control: en vez de mandarle a PX4 el waypoint lejano como setpoint de
posición, se publica una *zanahoria* que avanza a `cruise_speed` y nunca se
aleja más de `max_lead` metros del dron. Así la velocidad la define este nodo
(no los límites internos de PX4), el esquive puede desviar la trayectoria de
forma continua, y `tracking_error` mide algo con sentido: cuánto le cuesta al
dron seguir la referencia.
"""

import math

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_srvs.srv import Trigger
from sensor_msgs.msg import Range

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from uav_msgs.msg import MissionStatus, TargetArray

from uav_mission.avoidance import (
    INF,
    SIDE_LEFT,
    SIDE_RIGHT,
    DetourPlanner,
    ObstacleMonitor,
    bearing_between,
    distance_2d,
    wrap_pi,
)
from uav_mission.inspection import (
    SIDE_CCW,
    SIDE_CW,
    OrbitPlanner,
    select_target,
    standoff_point,
)

NAN = float('nan')
NAN3 = [NAN, NAN, NAN]

STATE_NAMES = {
    MissionStatus.STATE_IDLE: 'IDLE',
    MissionStatus.STATE_ARMING: 'ARMING',
    MissionStatus.STATE_TAKEOFF: 'TAKEOFF',
    MissionStatus.STATE_NAVIGATE: 'NAVIGATE',
    MissionStatus.STATE_AVOID: 'AVOID',
    MissionStatus.STATE_HOLD: 'HOLD',
    MissionStatus.STATE_RETURN: 'RETURN',
    MissionStatus.STATE_LAND: 'LAND',
    MissionStatus.STATE_DONE: 'DONE',
    MissionStatus.STATE_ABORTED: 'ABORTED',
    MissionStatus.STATE_PREEMPTED: 'PREEMPTED',
    MissionStatus.STATE_FAILED: 'FAILED',
    MissionStatus.STATE_SEARCH: 'SEARCH',
    MissionStatus.STATE_APPROACH: 'APPROACH',
    MissionStatus.STATE_ORBIT: 'ORBIT',
}

# Estados en los que este nodo maneja el dron y tiene que sostener el flujo de
# setpoints: si se corta más de 0.5 s, PX4 sale de OFFBOARD por failsafe.
FLYING_STATES = {
    MissionStatus.STATE_ARMING,
    MissionStatus.STATE_TAKEOFF,
    MissionStatus.STATE_NAVIGATE,
    MissionStatus.STATE_AVOID,
    MissionStatus.STATE_HOLD,
    MissionStatus.STATE_RETURN,
    MissionStatus.STATE_SEARCH,
    MissionStatus.STATE_APPROACH,
    MissionStatus.STATE_ORBIT,
}

# Estados de la misión de inspección. Se agrupan aparte porque comparten dos
# reglas: nunca pasan a STATE_AVOID (volverían a NAVIGATE al despejarse,
# abandonando la inspección en silencio) y vuelan todos a `inspect.altitude`.
INSPECT_STATES = {
    MissionStatus.STATE_SEARCH,
    MissionStatus.STATE_APPROACH,
    MissionStatus.STATE_ORBIT,
}

# Un estado que quede fuera de STATE_NAMES revienta el logueo de transiciones y
# el _publish_status; uno que quede fuera de FLYING_STATES deja de publicar el
# heartbeat de OFFBOARD sin ningún error visible, con el dron en el aire.
assert FLYING_STATES <= set(STATE_NAMES), 'hay un estado de vuelo sin nombre'
assert INSPECT_STATES <= FLYING_STATES, 'los estados de inspección tienen que volar'


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission_node')

        self._declare_params()

        # PX4 publica en BEST_EFFORT: si el suscriptor pide RELIABLE no matchea
        # y el tópico existe pero no llega nada nunca.
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.pub_status = self.create_publisher(MissionStatus, '/mission/status', 10)

        # OJO: el sufijo _v1 no es un capricho de nombres. PX4 versiona
        # cada mensaje uORB con su propio `MESSAGE_VERSION` (ver el .msg en
        # src/px4_msgs), y el bridge uXRCE-DDS publica bajo
        # `<tópico>_v<MESSAGE_VERSION>` en cuanto esa versión es mayor a 0.
        # VehicleLocalPosition y VehicleStatus tienen MESSAGE_VERSION=1 en PX4
        # v1.17.0 (con main eran 1 y 4), el
        # firmware con el que está sincronizado este submódulo — sin el
        # sufijo el tópico NUNCA llega (no es que llegue vacío: el bridge ni
        # siquiera lo publica ahí). Si resincronizás px4_msgs con otro
        # checkout de firmware (paso 5 del README) y esos MESSAGE_VERSION
        # cambian, hay que actualizar el sufijo acá también.
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self._on_vehicle_status, px4_qos)

        # El tracker publica con QoS por defecto, pero un suscriptor BEST_EFFORT
        # matchea igual y no acumula cola: una detección vieja no sirve.
        self.create_subscription(
            TargetArray, self.get_parameter('inspect.targets_topic').value,
            self._on_targets, px4_qos)

        self.create_service(Trigger, '/mission/start', self._srv_start)
        self.create_service(Trigger, '/mission/inspect', self._srv_inspect)
        self.create_service(Trigger, '/mission/pause', self._srv_pause)
        self.create_service(Trigger, '/mission/resume', self._srv_resume)
        self.create_service(Trigger, '/mission/cancel', self._srv_cancel)
        self.create_service(Trigger, '/mission/abort', self._srv_abort)

        # --- Estado interno ---
        self._state = MissionStatus.STATE_IDLE
        self._message = 'esperando /mission/start'
        self._waypoints = self._load_waypoints()
        self._wp_index = 0

        self._position = None        # (n, e, d) NED
        self._velocity = (0.0, 0.0, 0.0)
        self._heading = 0.0
        self._position_valid = False
        self._home = None            # (n, e, d) capturado al armar

        self._nav_state = None
        self._armed = False
        self._offboard_active = False

        self._carrot = None          # setpoint publicado (n, e, d)
        self._yaw_setpoint = 0.0
        self._distance_traveled = 0.0
        self._last_position = None

        self._setpoint_ticks = 0     # setpoints mandados antes de pedir OFFBOARD
        self._arm_attempts = 0
        self._last_arm_request = 0.0
        self._land_requested = False
        self._paused_from = None
        self._sensor_loss_warned = False
        self._hold_anchor = None     # posición latcheada al entrar a un hold
        self._speed_ramp_start = None  # arranque de la rampa de aceleración horizontal
        self._emergency_anchor = None  # posición latcheada mientras dura el freno frontal
        self._emergency_warned = False
        self._emergency_since = None   # desde cuándo el frente viene leyendo cerca, sin confirmar aún
        self._loop_error_logged = False

        # --- Inspección ---
        self._inspect_mode = False
        self._targets = []           # última lista del tracker
        self._targets_stamp = 0.0
        self._target = None          # objetivo activo (uav_msgs/Target)
        self._target_center = None   # centro latcheado de la órbita (n, e)
        self._inspected_ids = set()
        self._inspected_points = []
        self._search_swept = 0.0
        self._orbit = OrbitPlanner(
            radius=self.get_parameter('inspect.orbit_radius').value,
            faces=self.get_parameter('inspect.faces').value,
            direction=(SIDE_CCW if self.get_parameter('inspect.direction').value == 'ccw'
                       else SIDE_CW),
            angular_speed=(self.get_parameter('inspect.orbit_speed').value
                           / max(self.get_parameter('inspect.orbit_radius').value, 1e-3)),
            face_tolerance=self.get_parameter('inspect.face_tolerance').value,
            hold_sec=self.get_parameter('inspect.hold_sec').value,
            settle_speed=self.get_parameter('inspect.settle_speed').value)
        self._check_inspect_geometry()

        # --- Evasión ---
        self._monitor = ObstacleMonitor(
            front_cone_deg=self.get_parameter('avoid.front_cone_deg').value,
            stale_timeout=self.get_parameter('avoid.sensor_timeout').value,
        )
        self._planner = DetourPlanner(
            trigger_distance=self.get_parameter('avoid.trigger_distance').value,
            clear_distance=self.get_parameter('avoid.clear_distance').value,
            emergency_distance=self.get_parameter('avoid.emergency_distance').value,
            bypass_distance=self.get_parameter('avoid.bypass_distance').value,
            max_detour=self.get_parameter('avoid.max_detour').value,
            trigger_hold=self.get_parameter('avoid.trigger_hold').value,
            clear_hold=self.get_parameter('avoid.clear_hold').value,
            blocked_hold=self.get_parameter('avoid.blocked_hold').value,
            preferred_side=(SIDE_RIGHT
                            if self.get_parameter('avoid.preferred_side').value == 'right'
                            else SIDE_LEFT),
        )
        self._avoid_enabled = self.get_parameter('avoid.enabled').value
        self._avoid_active = False
        self._avoid_reason = ''
        self._avoid_lateral = 0.0
        self._subscribe_range_sensors()

        rate = self.get_parameter('control_rate').value
        self._dt = 1.0 / rate
        self.create_timer(self._dt, self._loop)

        self.get_logger().info(
            f'mission_node listo: {len(self._waypoints)} waypoints, '
            f'evasión {"activa" if self._avoid_enabled else "desactivada"}. '
            f'Llamá a /mission/start para despegar.')

        self._auto_start_pending = self.get_parameter('auto_start').value
        if self._auto_start_pending:
            self.get_logger().warn('auto_start activo: la misión arranca sola al haber posición válida')

    # ------------------------------------------------------------------
    # Parámetros
    # ------------------------------------------------------------------
    def _declare_params(self):
        # Waypoints como lista plana [norte, este, altura, norte, este, altura, ...]
        # en metros relativos al punto de despegue. La altura es positiva hacia
        # arriba (adentro se convierte al Down de NED) porque escribir alturas
        # negativas a mano es la forma más fácil de estrellar un dron.
        self.declare_parameter('waypoints', [10.0, 0.0, 5.0,
                                             10.0, 10.0, 5.0,
                                             0.0, 10.0, 5.0])
        self.declare_parameter('takeoff_altitude', 5.0)
        self.declare_parameter('cruise_speed', 2.0)
        # Cuánto tarda en llegar a cruise_speed al arrancar a volar horizontal
        # desde estar quieto (fin de TAKEOFF, salida de un HOLD, etc.), en vez
        # de pedirlo de un salto. Se detectó en vuelo real: un escalón de
        # velocidad de 0 a cruise_speed obliga a PX4 a un cabeceo fuerte para
        # alcanzar la referencia, y ese cabeceo apunta los sensores de
        # distancia horizontales (fijos al cuerpo) hacia el piso durante el
        # transitorio — el dron "ve" el piso como una pared justo adelante y
        # arranca el esquive contra un obstáculo que no existe.
        self.declare_parameter('nav.accel_ramp_sec', 1.5)
        self.declare_parameter('climb_speed', 1.5)
        self.declare_parameter('acceptance_radius', 1.0)
        self.declare_parameter('max_lead', 4.0)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('arm_timeout', 15.0)
        self.declare_parameter('land_at_end', True)

        self.declare_parameter('avoid.enabled', True)
        self.declare_parameter('avoid.range_topics', [''])
        self.declare_parameter('avoid.range_bearings_deg', [0.0])
        self.declare_parameter('avoid.trigger_distance', 5.0)
        self.declare_parameter('avoid.clear_distance', 7.0)
        self.declare_parameter('avoid.emergency_distance', 2.0)
        # Cuánto tiene que persistir una lectura cercana antes de frenar de
        # verdad. Cosys-AirSim puede entregar un valor basura (0 m, o incluso
        # negativo) en el primer instante tras el spawn; 0.3 s a 20 Hz son 6
        # ciclos seguidos de confirmación, suficiente para filtrar eso sin
        # demorar una frenada ante un obstáculo real de forma perceptible.
        self.declare_parameter('avoid.emergency_hold', 0.3)
        self.declare_parameter('avoid.bypass_distance', 3.0)
        self.declare_parameter('avoid.max_detour', 25.0)
        # Cuánto tiene que persistir "algo cerca" antes de arrancar a bordear
        # (mismo principio que clear_hold, para el sentido contrario). Un
        # glitch sincronizado de los 5 sensores puede durar bien menos de un
        # segundo y despejarse solo: sin este freno, cada uno de esos glitches
        # saca al dron de su rumbo para esquivar algo que nunca estuvo ahí. La
        # seguridad real la sigue poniendo `emergency_distance`, que se evalúa
        # aparte y con su propio freno.
        self.declare_parameter('avoid.trigger_hold', 0.3)
        self.declare_parameter('avoid.clear_hold', 0.7)
        # Cuánto tiene que persistir "los dos lados tapados" antes de rendirse.
        # Se vio en vuelo real: los 5 sensores pueden entregar un dato bajo
        # sincronizado y transitorio (glitch de arranque de AirSim) que se
        # despeja solo en menos de un segundo. Sin esto, un par de ciclos
        # malos aborta la misión entera.
        self.declare_parameter('avoid.blocked_hold', 0.4)
        self.declare_parameter('avoid.front_cone_deg', 40.0)
        self.declare_parameter('avoid.preferred_side', 'right')
        self.declare_parameter('avoid.sensor_timeout', 1.0)
        self.declare_parameter('avoid.hold_on_sensor_loss', True)
        self.declare_parameter('avoid.on_failure', 'return')  # 'return' | 'hold'

        # --- Inspección de objetivos (servicio /mission/inspect) -----------
        self.declare_parameter('inspect.targets_topic', '/tracking/targets')
        self.declare_parameter('inspect.altitude', 3.0)      # una sola altura para toda la misión
        self.declare_parameter('inspect.classes', [''])      # vacío = cualquier clase que reporte el tracker
        self.declare_parameter('inspect.orbit_radius', 9.0)
        self.declare_parameter('inspect.orbit_speed', 1.0)   # m/s sobre el arco
        self.declare_parameter('inspect.faces', 4)
        self.declare_parameter('inspect.direction', 'cw')    # 'cw' | 'ccw'
        self.declare_parameter('inspect.hold_sec', 3.0)
        self.declare_parameter('inspect.face_tolerance', 0.6)
        self.declare_parameter('inspect.settle_speed', 0.3)
        self.declare_parameter('inspect.max_lead', 2.0)      # freno del avance angular
        self.declare_parameter('inspect.min_standoff', 6.0)  # piso duro: nunca acercarse más que esto
        self.declare_parameter('inspect.dedupe_radius', 3.0)
        self.declare_parameter('inspect.target_stale_sec', 5.0)
        self.declare_parameter('inspect.max_target_range', 40.0)
        self.declare_parameter('inspect.max_target_stddev', 2.5)
        self.declare_parameter('search.yaw_rate', 0.35)      # rad/s girando en el lugar
        self.declare_parameter('search.sweep_margin', 0.2)   # rad de solape al cerrar la vuelta
        # FOV vertical de la cámara, para validar que el objetivo entre entero en
        # el cuadro a la altura y el radio elegidos. 640x360 con FOV_Degrees 90
        # en settings.json dan 2*atan(180/320) = 58.7°.
        self.declare_parameter('inspect.camera_vfov_deg', 58.7)

    def _list_param(self, name):
        """Parámetro de tipo lista, tolerando la lista vacía.

        Una lista vacía en el YAML (o en un `-p x:="[]"`) llega como override
        SIN TIPO: rclpy deja el parámetro declarado pero no inicializado y
        `get_parameter()` levanta en vez de devolver []. Es la misma trampa que
        documenta docs/yolo-deteccion.md para `classes`.
        """
        try:
            return list(self.get_parameter(name).value or [])
        except ParameterUninitializedException:
            return []

    def _load_waypoints(self):
        flat = list(self.get_parameter('waypoints').value)
        if len(flat) % 3 != 0:
            self.get_logger().error(
                f'waypoints tiene {len(flat)} valores, tiene que ser múltiplo de 3 '
                '(norte, este, altura). Se ignora la lista.')
            return []
        wps = []
        for i in range(0, len(flat), 3):
            north, east, alt = flat[i], flat[i + 1], flat[i + 2]
            if alt <= 0.0:
                self.get_logger().warn(
                    f'waypoint {i // 3} con altura {alt} m: se espera altura positiva '
                    'sobre el punto de despegue')
            wps.append((float(north), float(east), float(-alt)))
        for idx, wp in enumerate(wps):
            self.get_logger().info(
                f'  waypoint {idx}: N={wp[0]:.1f} E={wp[1]:.1f} alt={-wp[2]:.1f}')
        return wps

    def _subscribe_range_sensors(self):
        topics = [t for t in self.get_parameter('avoid.range_topics').value if t]
        bearings = list(self.get_parameter('avoid.range_bearings_deg').value)
        if not topics:
            if self._avoid_enabled:
                self.get_logger().warn(
                    'evasión activada pero avoid.range_topics está vacío: '
                    'la misión vuela sin esquive')
                self._avoid_enabled = False
            return
        if len(topics) != len(bearings):
            self.get_logger().error(
                f'avoid.range_topics ({len(topics)}) y avoid.range_bearings_deg '
                f'({len(bearings)}) tienen distinto largo: se desactiva la evasión')
            self._avoid_enabled = False
            return

        range_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        for topic, bearing_deg in zip(topics, bearings):
            bearing = math.radians(bearing_deg)
            self.create_subscription(
                Range, topic,
                lambda msg, name=topic, b=bearing: self._on_range(name, b, msg),
                range_qos)
            self.get_logger().info(f'  sensor de distancia: {topic} @ {bearing_deg:+.0f}°')

    def _check_inspect_geometry(self):
        """Avisa si el radio de órbita elegido no cierra con el resto.

        Son tres restricciones que se violan sin que nada falle a la vista: el
        vuelo sale igual, pero el objetivo se sale del cuadro o el esquive
        empieza a pelearse con la órbita.
        """
        radius = self.get_parameter('inspect.orbit_radius').value
        altitude = self.get_parameter('inspect.altitude').value
        standoff = self.get_parameter('inspect.min_standoff').value
        clear = self.get_parameter('avoid.clear_distance').value

        if radius < standoff:
            self.get_logger().warn(
                f'inspect.orbit_radius ({radius:.1f} m) es menor que inspect.min_standoff '
                f'({standoff:.1f} m): el piso de seguridad va a recortar la órbita')

        # Con el objetivo justo en el radio, el haz frontal lee ese valor. Si el
        # radio no supera clear_distance, el esquive se queda enganchado creyendo
        # que el objetivo es una pared que todavía no despejó.
        if radius <= clear:
            self.get_logger().warn(
                f'inspect.orbit_radius ({radius:.1f} m) no supera avoid.clear_distance '
                f'({clear:.1f} m): el esquive puede enredarse con el propio objetivo')

        # El objetivo se sale del cuadro por abajo cuando la depresión supera el
        # semi-FOV vertical: pasa cerca, no lejos.
        half_fov = math.radians(self.get_parameter('inspect.camera_vfov_deg').value) / 2.0
        if half_fov > 1e-3:
            min_distance = altitude / math.tan(half_fov)
            if radius < min_distance:
                self.get_logger().warn(
                    f'a {altitude:.1f} m de altura el objetivo se sale del cuadro por abajo '
                    f'antes de {min_distance:.1f} m, y el radio es {radius:.1f} m: '
                    'las cajas van a salir truncadas y la distancia sobreestimada')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_local_position(self, msg: VehicleLocalPosition):
        self._position_valid = msg.xy_valid and msg.z_valid
        if not self._position_valid:
            return
        position = (float(msg.x), float(msg.y), float(msg.z))
        if self._armed and self._last_position is not None:
            self._distance_traveled += math.dist(position, self._last_position)
        self._last_position = position
        self._position = position
        self._velocity = (float(msg.vx), float(msg.vy), float(msg.vz))
        self._heading = float(msg.heading)

    def _on_vehicle_status(self, msg: VehicleStatus):
        was_offboard = self._offboard_active
        self._armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self._nav_state = msg.nav_state
        self._offboard_active = msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

        # Si perdemos OFFBOARD sin haberlo pedido, alguien tomó el control desde
        # QGC. Pelearlo mandando setpoints sería exactamente lo que no hay que
        # hacer: nos apartamos.
        if (was_offboard and not self._offboard_active
                and self._state in FLYING_STATES and not self._land_requested):
            self._enter(MissionStatus.STATE_PREEMPTED,
                        'el dron salió de OFFBOARD desde afuera: control cedido')

    def _on_range(self, name, bearing, msg: Range):
        self._monitor.update(name, bearing, float(msg.range), float(msg.max_range),
                             self._now_sec())

    def _on_targets(self, msg: TargetArray):
        """Última foto de lo que ve el tracker.

        Sólo se guarda: la lógica corre en el timer de control. El nodo de
        percepción y este comparten tópicos, nunca el lazo de 20 Hz.
        """
        wanted = [c for c in self._list_param('inspect.classes') if c]
        self._targets = [t for t in msg.targets if not wanted or t.class_id in wanted]
        self._targets_stamp = self._now_sec()

    # ------------------------------------------------------------------
    # Servicios
    # ------------------------------------------------------------------
    def _srv_start(self, request, response):
        if self._state in FLYING_STATES:
            response.success = False
            response.message = f'la misión ya está corriendo ({STATE_NAMES[self._state]})'
            return response
        if not self._waypoints:
            response.success = False
            response.message = 'no hay waypoints cargados'
            return response
        if not self._position_valid or self._position is None:
            response.success = False
            response.message = 'todavía no hay posición local válida de PX4'
            return response
        self._start_mission(inspect=False)
        response.success = True
        response.message = f'misión iniciada con {len(self._waypoints)} waypoints'
        return response

    def _srv_inspect(self, request, response):
        """Arranca la misión de inspección: buscar objetivos y orbitarlos."""
        if self._state in FLYING_STATES:
            response.success = False
            response.message = f'la misión ya está corriendo ({STATE_NAMES[self._state]})'
            return response
        if not self._waypoints:
            response.success = False
            response.message = ('no hay waypoints cargados: se usan como puntos de '
                                'búsqueda, hace falta al menos uno')
            return response
        if not self._position_valid or self._position is None:
            response.success = False
            response.message = 'todavía no hay posición local válida de PX4'
            return response
        self._start_mission(inspect=True)
        response.success = True
        response.message = (f'inspección iniciada: {len(self._waypoints)} puntos de búsqueda, '
                            f'órbita de {self._orbit.faces} caras a '
                            f'{self.get_parameter("inspect.orbit_radius").value:.1f} m')
        return response

    def _srv_pause(self, request, response):
        if self._state not in (MissionStatus.STATE_NAVIGATE, MissionStatus.STATE_AVOID,
                               MissionStatus.STATE_TAKEOFF, MissionStatus.STATE_RETURN,
                               MissionStatus.STATE_SEARCH, MissionStatus.STATE_APPROACH,
                               MissionStatus.STATE_ORBIT):
            response.success = False
            response.message = f'no se puede pausar en {STATE_NAMES[self._state]}'
            return response
        self._paused_from = self._state
        self._planner.reset()
        self._enter(MissionStatus.STATE_HOLD, 'pausada: manteniendo posición')
        response.success = True
        response.message = 'misión pausada'
        return response

    def _srv_resume(self, request, response):
        if self._state != MissionStatus.STATE_HOLD:
            response.success = False
            response.message = f'no está pausada (estado {STATE_NAMES[self._state]})'
            return response
        target = self._paused_from or MissionStatus.STATE_NAVIGATE
        self._paused_from = None

        # Reanudar una maniobra que quedó a medias con su estado congelado sería
        # un salto lateral del setpoint: mientras estuvo en HOLD el dron derivó y
        # el ángulo de órbita quedó viejo. Se recalculan contra la posición real.
        if target == MissionStatus.STATE_ORBIT and self._target_center is not None:
            self._orbit.start(self._target_center, self._position[:2])
        elif target == MissionStatus.STATE_SEARCH:
            self._search_swept = 0.0
            self._hold_anchor = (self._position[0], self._position[1])

        if target in (MissionStatus.STATE_NAVIGATE, MissionStatus.STATE_RETURN,
                     MissionStatus.STATE_APPROACH):
            self._speed_ramp_start = self._now_sec()  # venía frenado en HOLD: retomar suave

        self._enter(target, 'misión reanudada')
        response.success = True
        response.message = 'misión reanudada'
        return response

    def _srv_cancel(self, request, response):
        """Cancelación ordenada: vuelve al punto de despegue y aterriza."""
        if self._state not in FLYING_STATES:
            response.success = False
            response.message = f'nada que cancelar (estado {STATE_NAMES[self._state]})'
            return response
        self._planner.reset()
        self._carrot = list(self._position)
        self._enter(MissionStatus.STATE_RETURN, 'misión cancelada: volviendo al despegue')
        response.success = True
        response.message = 'cancelada, volviendo al punto de despegue'
        return response

    def _srv_abort(self, request, response):
        """Terminación inmediata: aterriza donde está, sin volver."""
        if not self._armed:
            response.success = False
            response.message = 'el dron no está armado'
            return response
        self._planner.reset()
        self._request_land('misión abortada: aterrizaje inmediato',
                           land_state=MissionStatus.STATE_ABORTED)
        response.success = True
        response.message = 'abortada, aterrizando en el lugar'
        return response

    # ------------------------------------------------------------------
    # Máquina de estados
    # ------------------------------------------------------------------
    def _start_mission(self, inspect=False):
        self._wp_index = 0
        self._distance_traveled = 0.0
        self._land_requested = False
        self._arm_attempts = 0
        self._setpoint_ticks = 0
        self._last_arm_request = 0.0
        self._planner.reset()
        self._home = self._position
        self._carrot = list(self._position)
        self._yaw_setpoint = self._heading
        self._inspect_mode = inspect
        self._target = None
        self._target_center = None
        self._inspected_ids = set()
        self._inspected_points = []
        self._search_swept = 0.0
        self._enter(MissionStatus.STATE_ARMING, 'armando y entrando en OFFBOARD')

    def _enter(self, state, message):
        if state != self._state:
            self.get_logger().info(f'{STATE_NAMES[self._state]} -> {STATE_NAMES[state]}: {message}')
            # El hold se ancla donde estábamos AL ENTRAR y no donde estemos en
            # cada ciclo: si se re-anclara siempre, el dron seguiría su propia
            # deriva en vez de mantener la posición, y un giro de búsqueda de
            # 18 s lo haría caminar metros.
            if state == MissionStatus.STATE_HOLD and self._position is not None:
                self._hold_anchor = (self._position[0], self._position[1])
        self._state = state
        self._message = message

    def _loop(self):
        """Un ciclo de control. Nunca puede tirar una excepción hacia afuera.

        Si escapara una, saldría de `spin()`, se saltearía `land_on_shutdown()` y
        el nodo moriría con el dron armado en el aire, esperando el failsafe de
        PX4. Ante cualquier error se pasa a HOLD y se sigue publicando: mantener
        el flujo de setpoints es más importante que la maniobra que se estuviera
        haciendo.
        """
        try:
            self._step_loop()
        except Exception as exc:                    # noqa: BLE001 - a propósito
            if not self._loop_error_logged:
                self.get_logger().error(
                    f'error en el lazo de control, se pasa a HOLD: {exc!r}')
                self._loop_error_logged = True
            if self._state in FLYING_STATES:
                self._enter(MissionStatus.STATE_HOLD, f'error interno: {exc!r}')
                if self._position is not None and self._carrot is not None:
                    self._publish_offboard_mode()
                    self._publish_setpoint()

    def _step_loop(self):
        if (self._auto_start_pending and self._state == MissionStatus.STATE_IDLE
                and self._position_valid and self._position is not None and self._waypoints):
            self._auto_start_pending = False
            self._start_mission()

        if self._state in FLYING_STATES:
            if self._position is None:
                return
            self._publish_offboard_mode()
            self._step_flight()
            self._publish_setpoint()
        elif self._state == MissionStatus.STATE_LAND:
            self._step_landing()
        elif self._state == MissionStatus.STATE_ABORTED:
            self._step_landing()
        self._publish_status()

    def _step_flight(self):
        if self._state == MissionStatus.STATE_ARMING:
            self._step_arming()
            return

        # Freno de emergencia frontal, antes que cualquier otra cosa y para todos
        # los estados. El planificador de esquive sólo mira `emergency_distance`
        # de costado, así que hasta acá nada reaccionaba a tener algo pegado
        # adelante. Vuela igual mientras se esquivan paredes; deja de volar
        # cuando el dron se acerca a objetos a propósito.
        #
        # A propósito NO transiciona a HOLD: es un frenado transitorio que se
        # suelta solo apenas el frente se despeja, igual que el resto del
        # esquive de este nodo (la pérdida de sensores tampoco pide intervención
        # humana). Cambiar de estado acá obligaría a un /mission/resume manual
        # cada vez que la estimación de rango se equivoca por poco, y eso rompe
        # justo lo que se le pide al dron: acercarse solo, sin que alguien tenga
        # que destrabarlo.
        #
        # Además se exige que la lectura cercana persista `emergency_hold`
        # segundos antes de frenar de verdad — mismo principio que `clear_hold`
        # ya aplica en el sentido contrario en DetourPlanner (avoidance.py). Se
        # comprobó en vivo: Cosys-AirSim puede entregar 0 m o incluso una
        # distancia negativa en el primer instante tras el spawn, antes de que
        # el motor de físicas asiente la posición del dron. Un solo ciclo malo
        # no debería congelar la misión entera.
        now = self._now_sec()
        front, _bearing = self._monitor.front_min(now)
        if front < self.get_parameter('avoid.emergency_distance').value:
            if self._emergency_since is None:
                self._emergency_since = now
            held_for = now - self._emergency_since
            if held_for >= self.get_parameter('avoid.emergency_hold').value:
                if self._emergency_anchor is None:
                    self._emergency_anchor = (self._position[0], self._position[1])
                if not self._emergency_warned:
                    self.get_logger().warn(
                        f'freno de emergencia: algo a {front:.1f} m al frente, '
                        'frenando en el lugar')
                    self._emergency_warned = True
                self._carrot[0], self._carrot[1] = self._emergency_anchor
                self._clamp_lead()
                self._message = f'freno de emergencia: algo a {front:.1f} m al frente'
                return
            # Todavía dentro de la ventana de confirmación: no se frena, pero
            # tampoco se avanza a ciegas. El resto del ciclo sigue su curso
            # normal (evasión / navegación) con la carrot de este mismo tick.
        else:
            self._emergency_since = None
            if self._emergency_anchor is not None:
                self.get_logger().info('freno de emergencia liberado: el frente está despejado')
                self._speed_ramp_start = self._now_sec()  # venía frenado en seco: retomar suave
            self._emergency_anchor = None
            self._emergency_warned = False

        avoid_cmd = self._evaluate_avoidance()

        if self._state == MissionStatus.STATE_HOLD:
            self._hold_position()
            return
        if self._state == MissionStatus.STATE_TAKEOFF:
            self._step_takeoff()
            return
        if self._state == MissionStatus.STATE_RETURN:
            self._step_return(avoid_cmd)
            return
        if self._state == MissionStatus.STATE_SEARCH:
            self._step_search()
            return
        if self._state == MissionStatus.STATE_APPROACH:
            self._step_approach(avoid_cmd)
            return
        if self._state == MissionStatus.STATE_ORBIT:
            self._step_orbit()
            return
        self._step_navigate(avoid_cmd)

    def _step_arming(self):
        # PX4 rechaza el cambio a OFFBOARD si no viene recibiendo setpoints, así
        # que primero se manda el flujo un rato y recién ahí se pide el modo.
        self._carrot = list(self._position)
        self._setpoint_ticks += 1
        if self._setpoint_ticks < int(1.0 / self._dt):
            return

        now = self._now_sec()
        if self._offboard_active and self._armed:
            self._home = self._position
            self._carrot = list(self._position)
            self._enter(MissionStatus.STATE_TAKEOFF,
                        f'despegando a {self._mission_altitude():.1f} m')
            return

        if now - self._last_arm_request >= 1.0:
            self._last_arm_request = now
            self._arm_attempts += 1
            if not self._offboard_active:
                # param1=1 (custom mode), param2=6 (PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            if not self._armed:
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

        if self._arm_attempts * 1.0 > self.get_parameter('arm_timeout').value:
            self._enter(MissionStatus.STATE_FAILED,
                        'no se pudo armar ni entrar en OFFBOARD: revisá los preflight checks en QGC')

    def _mission_altitude(self):
        """Altura de crucero, positiva hacia arriba.

        La inspección vuela toda a una sola altura. Mezclar la altura de los
        waypoints con la de la órbita metería un tramo vertical implícito en cada
        transición, y como `_step_navigate` mide la distancia al waypoint en 3D,
        el waypoint no se daría por alcanzado hasta que converja también la
        altura.
        """
        if self._inspect_mode:
            return self.get_parameter('inspect.altitude').value
        return self.get_parameter('takeoff_altitude').value

    def _step_takeoff(self):
        target = (self._home[0], self._home[1], -self._mission_altitude())
        self._move_carrot_vertical(target[2])
        self._move_carrot_horizontal(target, self.get_parameter('cruise_speed').value)
        if abs(self._position[2] - target[2]) <= self.get_parameter('acceptance_radius').value:
            self._speed_ramp_start = self._now_sec()
            self._enter(MissionStatus.STATE_NAVIGATE, 'rumbo al waypoint 0')

    def _step_navigate(self, avoid_cmd):
        target = self._waypoints[self._wp_index]

        if self._inspect_mode:
            # En inspección los waypoints son puntos de búsqueda: se les toma el
            # norte y el este, pero la altura la manda `inspect.altitude` para
            # que toda la misión vuele a un solo nivel.
            target = (target[0], target[1], -self._mission_altitude())

            # Un objetivo que aparece en el camino corta el tramo: no hace falta
            # llegar al punto de búsqueda para atenderlo.
            if not self._avoid_active and self._take_next_target():
                return

        self._fly_towards(target, avoid_cmd)

        if self._avoid_active:
            return  # mientras esquiva no se cuenta el waypoint como alcanzado

        if self._distance_to(target) <= self.get_parameter('acceptance_radius').value:
            if self._inspect_mode:
                self._hold_anchor = (self._position[0], self._position[1])
                self._search_swept = 0.0
                self._enter(MissionStatus.STATE_SEARCH,
                            f'punto de búsqueda {self._wp_index}: barriendo con la cámara')
                return
            self._wp_index += 1
            if self._wp_index >= len(self._waypoints):
                if self.get_parameter('land_at_end').value:
                    self._enter(MissionStatus.STATE_RETURN, 'waypoints completados: volviendo')
                else:
                    self._enter(MissionStatus.STATE_HOLD, 'waypoints completados: manteniendo posición')
                    self._paused_from = None
            else:
                self._enter(MissionStatus.STATE_NAVIGATE, f'rumbo al waypoint {self._wp_index}')

    def _step_return(self, avoid_cmd):
        # Se vuelve a la vertical del despegue manteniendo la altura actual, y
        # recién ahí se baja: cruzar en diagonal hacia el piso es la forma
        # rápida de encontrarse un obstáculo por abajo, donde no hay sensores.
        target = (self._home[0], self._home[1], self._carrot[2])
        self._fly_towards(target, avoid_cmd)
        if distance_2d(self._position[:2], self._home[:2]) <= self.get_parameter('acceptance_radius').value:
            self._request_land('sobre el punto de despegue: aterrizando')

    def _fly_towards(self, target, avoid_cmd):
        speed = self._ramped_speed()
        self._move_carrot_vertical(target[2])

        if avoid_cmd is not None and avoid_cmd.active:
            if avoid_cmd.direction is None:
                self._freeze_carrot_horizontal()
            else:
                self._move_carrot_along(avoid_cmd.direction, speed)
            if avoid_cmd.yaw is not None:
                self._yaw_setpoint = avoid_cmd.yaw
            return

        self._move_carrot_horizontal(target, speed)

    def _ramped_speed(self):
        """`cruise_speed`, o menos si venimos saliendo recién de estar quietos.

        Verificado en vuelo real: pedirle a PX4 un salto de velocidad de 0 a
        `cruise_speed` de un tick al otro se resuelve con un cabeceo fuerte
        para alcanzar la referencia — y ese cabeceo apunta los sensores de
        distancia horizontales (fijos al cuerpo, sin compensar actitud) hacia
        el piso durante el transitorio. El síntoma es indistinguible de un
        obstáculo real: el dron "ve" el piso como una pared justo adelante y
        arranca una maniobra de esquive contra algo que no existe. Empezar en
        `cruise_speed` y subir en rampa evita el cabeceo que lo dispara.
        """
        cruise_speed = self.get_parameter('cruise_speed').value
        if self._speed_ramp_start is None:
            return cruise_speed
        ramp_sec = self.get_parameter('nav.accel_ramp_sec').value
        if ramp_sec <= 0.0:
            self._speed_ramp_start = None
            return cruise_speed
        elapsed = self._now_sec() - self._speed_ramp_start
        if elapsed >= ramp_sec:
            self._speed_ramp_start = None
            return cruise_speed
        min_speed = min(0.3, cruise_speed)
        return min_speed + (cruise_speed - min_speed) * (elapsed / ramp_sec)

    def _hold_position(self):
        """Mantener la posición del ancla, no la posición actual.

        `_freeze_carrot_horizontal()` re-ancla la referencia donde esté el dron
        en cada ciclo, así que en vez de mantener la posición sigue su propia
        deriva. Con el ancla latcheada al entrar, el hold es un hold de verdad.
        """
        if self._hold_anchor is None:
            self._hold_anchor = (self._position[0], self._position[1])
        self._carrot[0], self._carrot[1] = self._hold_anchor
        self._clamp_lead()

    # ------------------------------------------------------------------
    # Inspección de objetivos
    # ------------------------------------------------------------------
    def _fresh_targets(self):
        """Objetivos del tracker, o lista vacía si dejó de publicar."""
        if self._now_sec() - self._targets_stamp > self.get_parameter(
                'inspect.target_stale_sec').value:
            return []
        return self._targets

    def _take_next_target(self):
        """Si hay un objetivo pendiente, lo toma y pasa a APPROACH.

        Devuelve True si cambió de estado. Se marca como inspeccionado **al
        tomarlo**, no al terminar la órbita: una órbita dura más de un minuto, y
        si la pista muere en el medio el id ya no existiría al salir. Marcando
        acá, una órbita interrumpida es un salteo y no un bucle infinito sobre la
        misma persona.
        """
        targets = self._fresh_targets()
        if not targets:
            return False

        target, skipped = select_target(
            targets, self._position[:2], self._inspected_ids, self._inspected_points,
            self.get_parameter('inspect.dedupe_radius').value,
            max_range=self.get_parameter('inspect.max_target_range').value,
            max_stddev=self.get_parameter('inspect.max_target_stddev').value)

        for skipped_target, reason in skipped:
            # A nivel WARN a propósito: es la única forma de distinguir "no
            # repite objetivos" de "descartó en silencio uno de verdad".
            self.get_logger().warn(
                f'objetivo #{skipped_target.id} ({skipped_target.class_id}) salteado: {reason}')

        if target is None:
            return False

        self._target = target
        self._target_center = (target.position.x, target.position.y)
        self._inspected_ids.add(target.id)
        self._inspected_points.append(self._target_center)
        self._enter(MissionStatus.STATE_APPROACH,
                    f'objetivo #{target.id} ({target.class_id}) a '
                    f'{distance_2d(self._position[:2], self._target_center):.1f} m')
        return True

    def _step_search(self):
        """Girar en el lugar barriendo con la cámara.

        Al entrar ya se consultó al tracker (`_take_next_target`), así que si
        había algo pendiente ni siquiera se llega a girar: N objetivos en un
        mismo punto cuestan un solo barrido, no N.
        """
        self._move_carrot_vertical(-self._mission_altitude())
        self._hold_position()

        if self._take_next_target():
            return

        step = self.get_parameter('search.yaw_rate').value * self._dt
        self._yaw_setpoint = wrap_pi(self._yaw_setpoint + step)
        self._search_swept += step

        sweep = 2.0 * math.pi + self.get_parameter('search.sweep_margin').value
        if self._search_swept < sweep:
            self._message = (f'barriendo {math.degrees(self._search_swept):.0f}° '
                             f'de {math.degrees(sweep):.0f}°')
            return

        # Vuelta completa sin encontrar nada: al próximo punto de búsqueda.
        self._wp_index += 1
        self._search_swept = 0.0
        if self._wp_index >= len(self._waypoints):
            self._enter(MissionStatus.STATE_RETURN,
                        f'búsqueda terminada: {len(self._inspected_ids)} objetivos inspeccionados')
        else:
            self._enter(MissionStatus.STATE_NAVIGATE,
                        f'nada acá: rumbo al punto de búsqueda {self._wp_index}')

    def _step_approach(self, avoid_cmd):
        """Ir al punto de la órbita, sobre el lado del objetivo en el que ya estamos."""
        self._refresh_target_center()
        radius = max(self.get_parameter('inspect.orbit_radius').value,
                     self.get_parameter('inspect.min_standoff').value)
        standoff = standoff_point(self._target_center, self._position[:2], radius)
        target = (standoff[0], standoff[1], -self._mission_altitude())

        self._fly_towards(target, avoid_cmd)

        # El yaw se fija DESPUÉS de mover la zanahoria y siempre apuntando al
        # objetivo. `_move_carrot_horizontal` lo dejaría apuntando al punto de
        # standoff, que sólo coincide con el objetivo mientras nada perturbe la
        # trayectoria: un desvío de esquive o un refinamiento del tracker rompen
        # la colinealidad y, con 90° de campo visual, el objetivo se pierde.
        self._yaw_setpoint = bearing_between(self._position[:2], self._target_center)

        if distance_2d(self._position[:2], standoff) <= self.get_parameter(
                'acceptance_radius').value:
            self._orbit.start(self._target_center, self._position[:2])
            self._enter(MissionStatus.STATE_ORBIT,
                        f'orbitando #{self._target.id} en {self._orbit.faces} caras')

    def _step_orbit(self):
        """Rodear el objetivo parando en cada cara.

        El centro quedó latcheado al entrar y no se toca: un tracker que tiembla
        un metro movería el círculo bajo el dron 20 veces por segundo. Como
        efecto secundario, perder el objetivo a mitad de maniobra deja de
        importar — la geometría se termina igual.
        """
        self._move_carrot_vertical(-self._mission_altitude())

        # El ángulo sólo avanza si el dron viene siguiendo la referencia. Si se
        # trabara y theta siguiera integrando, el recorte de `max_lead` pondría
        # la zanahoria sobre una cuerda del círculo — y con suficiente atraso,
        # sobre el objetivo.
        tracking_ok = (distance_2d(self._position[:2], self._carrot[:2])
                       < self.get_parameter('inspect.max_lead').value)

        cmd = self._orbit.update(
            self._now_sec(), self._dt, self._position[:2],
            math.hypot(self._velocity[0], self._velocity[1]), tracking_ok)

        self._carrot[0], self._carrot[1] = cmd.carrot_ne
        self._enforce_min_standoff()
        self._clamp_lead()

        # El yaw sigue al objetivo vivo mientras la pista esté fresca; si no,
        # al centro latcheado, que es donde el objetivo estaba la última vez.
        self._yaw_setpoint = bearing_between(self._position[:2], self._live_target_center())
        self._message = cmd.reason

        if cmd.done:
            self._enter(MissionStatus.STATE_SEARCH,
                        f'#{self._target.id} inspeccionado: buscando el próximo')
            self._hold_anchor = (self._position[0], self._position[1])
            self._search_swept = 0.0
            self._target = None

    def _refresh_target_center(self):
        """Actualiza el centro con la mejor estimación mientras aún no orbitamos."""
        for target in self._fresh_targets():
            if target.id == self._target.id:
                self._target = target
                self._target_center = (target.position.x, target.position.y)
                return

    def _live_target_center(self):
        for target in self._fresh_targets():
            if self._target is not None and target.id == self._target.id and target.visible:
                return (target.position.x, target.position.y)
        return self._target_center

    def _enforce_min_standoff(self):
        """Piso duro: nunca acercar la referencia más que esto al objetivo.

        La distancia sale del alto de la caja, y todos sus modos de falla
        (oclusión, alguien agachado, una altura mal cargada en la tabla) fallan
        para el mismo lado: hacen creer que el objetivo está MÁS LEJOS. Sin un
        piso independiente de la visión, ese error se realimenta hasta el choque.
        """
        if self._target_center is None:
            return
        floor = self.get_parameter('inspect.min_standoff').value
        distance = distance_2d(self._carrot[:2], self._target_center)
        if distance >= floor or distance < 1e-6:
            return
        bearing = bearing_between(self._target_center, self._carrot[:2])
        self._carrot[0] = self._target_center[0] + floor * math.cos(bearing)
        self._carrot[1] = self._target_center[1] + floor * math.sin(bearing)

    # ------------------------------------------------------------------
    # Evasión
    # ------------------------------------------------------------------
    def _active_goal(self):
        """Hacia dónde apunta la misión ahora mismo, según el estado.

        Existe para que nadie indexe `self._waypoints[self._wp_index]` derecho:
        el índice se pasa del final de la lista al agotarse los puntos de
        búsqueda, y un IndexError acá tira abajo el timer de control entero.
        """
        if self._state == MissionStatus.STATE_RETURN and self._home is not None:
            return (self._home[0], self._home[1], self._carrot[2])
        if self._state in INSPECT_STATES and self._target_center is not None:
            return (self._target_center[0], self._target_center[1], self._carrot[2])
        if not self._waypoints:
            return tuple(self._carrot)
        return self._waypoints[min(self._wp_index, len(self._waypoints) - 1)]

    def _evaluate_avoidance(self):
        # ORBIT y SEARCH quedan fuera del planificador a propósito. Es un
        # algoritmo tipo *bug*: congela el rumbo con el que chocó y después
        # avanza `bypass_distance` sobre ese mismo rumbo para pasar el borde del
        # obstáculo. Sobre un círculo eso significa derrapar perpendicular a una
        # recta que no tiene nada que ver y después cruzar tres metros justo por
        # encima del objetivo. En esos estados queda sólo el freno de emergencia
        # frontal de `_step_flight`.
        if not self._avoid_enabled or self._state not in (
                MissionStatus.STATE_NAVIGATE, MissionStatus.STATE_AVOID,
                MissionStatus.STATE_RETURN, MissionStatus.STATE_APPROACH):
            self._avoid_active = False
            return None

        now = self._now_sec()
        if self._monitor.all_stale(now):
            if not self._sensor_loss_warned:
                self.get_logger().warn('se cortaron los sensores de distancia')
                self._sensor_loss_warned = True
            if self.get_parameter('avoid.hold_on_sensor_loss').value:
                self._avoid_active = True
                self._avoid_reason = 'sin datos de los sensores de distancia'
                return _HOLD_COMMAND
            self._avoid_active = False
            return None
        self._sensor_loss_warned = False

        target = self._active_goal()
        bearing = bearing_between(self._position[:2], target[:2])
        cmd = self._planner.update(now, self._position[:2], bearing, self._monitor)

        self._avoid_active = cmd.active
        self._avoid_reason = cmd.reason
        self._avoid_lateral = cmd.lateral

        if cmd.failed:
            on_failure = self.get_parameter('avoid.on_failure').value
            self.get_logger().error(f'la maniobra de esquive no prosperó: {cmd.reason}')
            self.get_logger().error(
                f'  lecturas crudas: {self._monitor.debug_snapshot(now)}')
            self._planner.reset()
            self._avoid_active = False
            if on_failure == 'return' and self._state != MissionStatus.STATE_RETURN:
                self._enter(MissionStatus.STATE_RETURN, f'evasión sin salida ({cmd.reason}): volviendo')
            else:
                self._enter(MissionStatus.STATE_HOLD, f'evasión sin salida ({cmd.reason}): en espera')
                self._paused_from = None
            return None

        if cmd.active and self._state == MissionStatus.STATE_NAVIGATE:
            self._enter(MissionStatus.STATE_AVOID, cmd.reason)
            self.get_logger().warn(
                f'  lecturas crudas al entrar a AVOID: {self._monitor.debug_snapshot(now)}')
        elif not cmd.active and self._state == MissionStatus.STATE_AVOID:
            self._enter(MissionStatus.STATE_NAVIGATE, f'rumbo al waypoint {self._wp_index}')
        elif cmd.active:
            self._message = cmd.reason

        return cmd

    # ------------------------------------------------------------------
    # Zanahoria
    # ------------------------------------------------------------------
    def _move_carrot_horizontal(self, target, speed):
        delta_n = target[0] - self._carrot[0]
        delta_e = target[1] - self._carrot[1]
        remaining = math.hypot(delta_n, delta_e)
        step = speed * self._dt
        if remaining <= step or remaining < 1e-6:
            self._carrot[0], self._carrot[1] = target[0], target[1]
        else:
            self._carrot[0] += delta_n / remaining * step
            self._carrot[1] += delta_e / remaining * step
        if distance_2d(self._position[:2], target[:2]) > 0.5:
            self._yaw_setpoint = bearing_between(self._position[:2], target[:2])
        self._clamp_lead()

    def _move_carrot_along(self, direction, speed):
        step = speed * self._dt
        self._carrot[0] += direction[0] * step
        self._carrot[1] += direction[1] * step
        self._clamp_lead()

    def _freeze_carrot_horizontal(self):
        self._carrot[0] = self._position[0]
        self._carrot[1] = self._position[1]

    def _move_carrot_vertical(self, target_d):
        delta = target_d - self._carrot[2]
        step = self.get_parameter('climb_speed').value * self._dt
        self._carrot[2] += math.copysign(min(abs(delta), step), delta)

    def _clamp_lead(self):
        """No dejar que la referencia se escape del dron.

        Si el dron no puede seguirla (viento, una pared, saturación), la
        zanahoria se iría al infinito y el setpoint dejaría de tener relación con
        la realidad. Limitarla también hace que `tracking_error` sea una métrica
        útil en vez de una rampa.
        """
        max_lead = self.get_parameter('max_lead').value
        error_n = self._carrot[0] - self._position[0]
        error_e = self._carrot[1] - self._position[1]
        lead = math.hypot(error_n, error_e)
        if lead > max_lead:
            scale = max_lead / lead
            self._carrot[0] = self._position[0] + error_n * scale
            self._carrot[1] = self._position[1] + error_e * scale

    # ------------------------------------------------------------------
    # Aterrizaje y salida
    # ------------------------------------------------------------------
    def _request_land(self, message, land_state=MissionStatus.STATE_LAND):
        self._land_requested = True
        self._enter(land_state, message)
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def _step_landing(self):
        # PX4 puede tardar unos ciclos en aceptar el cambio de modo; se insiste
        # mientras siga en OFFBOARD. Una vez en AUTO_LAND hay que dejar de
        # publicar setpoints o el modo offboard se vuelve a activar.
        if self._offboard_active:
            self._publish_offboard_mode()
            self._publish_setpoint()
            self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return
        if not self._armed and self._state != MissionStatus.STATE_ABORTED:
            self._enter(MissionStatus.STATE_DONE, 'misión completada, dron desarmado')
        elif not self._armed:
            self._message = 'abortada, dron desarmado'

    def land_on_shutdown(self):
        """Ctrl-C con el dron en el aire: pedir aterrizaje antes de morir.

        Si el nodo desaparece sin avisar, PX4 dispara su propio failsafe por
        pérdida de offboard, que según la configuración puede ser un RTL
        inesperado. Mejor decidirlo nosotros.
        """
        if not self._armed:
            return
        self.get_logger().warn('cerrando con el dron armado: mandando LAND')
        for _ in range(5):
            self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------
    # Publicadores
    # ------------------------------------------------------------------
    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.pub_offboard.publish(msg)

    def _publish_setpoint(self):
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [float(self._carrot[0]), float(self._carrot[1]), float(self._carrot[2])]
        # NaN = "no controles esto": dejamos que PX4 resuelva velocidad y
        # aceleración a partir de la posición.
        msg.velocity = NAN3
        msg.acceleration = NAN3
        msg.jerk = NAN3
        msg.yaw = float(wrap_pi(self._yaw_setpoint))
        msg.yawspeed = NAN
        self.pub_setpoint.publish(msg)

    def _send_command(self, command, param1=0.0, param2=0.0, param3=0.0,
                      param4=0.0, param5=0.0, param6=0.0, param7=0.0):
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1, msg.param2, msg.param3, msg.param4 = param1, param2, param3, param4
        msg.param5, msg.param6, msg.param7 = param5, param6, param7
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.pub_command.publish(msg)

    def _distance_to(self, target):
        return math.dist(self._position, target)

    def _publish_status(self):
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.state = self._state
        msg.state_name = STATE_NAMES[self._state]
        msg.waypoint_index = self._wp_index
        msg.waypoint_count = len(self._waypoints)
        msg.message = self._message

        if self._position is not None and self._waypoints:
            target = self._waypoints[min(self._wp_index, len(self._waypoints) - 1)]
            msg.distance_to_waypoint = float(self._distance_to(target))
            msg.distance_horizontal = float(distance_2d(self._position[:2], target[:2]))
            msg.distance_vertical = float(self._position[2] - target[2])
        if self._position is not None and self._home is not None:
            msg.distance_to_home = float(math.dist(self._position, self._home))
            msg.altitude = float(self._home[2] - self._position[2])
        if self._position is not None and self._carrot is not None:
            msg.tracking_error = float(math.dist(self._position, self._carrot))
        msg.distance_traveled = float(self._distance_traveled)
        msg.ground_speed = float(math.hypot(self._velocity[0], self._velocity[1]))

        obstacle, bearing = self._monitor.front_min(self._now_sec())
        msg.avoiding = self._avoid_active
        # "Nada a la vista" viaja como NaN y no como inf: Foxglove dibuja un
        # hueco en la serie, mientras que un inf le rompe el autoescalado del
        # eje Y y deja el resto del gráfico aplastado.
        msg.obstacle_distance = NAN if obstacle == INF else float(obstacle)
        msg.obstacle_bearing = float(bearing)
        msg.detour_lateral = float(self._avoid_lateral)
        msg.avoid_reason = self._avoid_reason

        msg.target_id = int(self._target.id) if self._target is not None else -1
        msg.target_class = self._target.class_id if self._target is not None else ''
        # NaN y no cero cuando no hay objetivo: cero sería una distancia válida y
        # Foxglove la dibujaría como si el dron estuviera encima de algo.
        msg.target_distance = NAN
        if self._position is not None and self._target_center is not None:
            msg.target_distance = float(distance_2d(self._position[:2], self._target_center))
        msg.orbit_face = int(self._orbit.face_index)
        msg.orbit_faces = int(self._orbit.faces)
        msg.targets_known = len(self._fresh_targets())
        msg.targets_inspected = len(self._inspected_ids)

        self.pub_status.publish(msg)


class _HoldCommand:
    """Orden de frenar en seco, sin planificador de por medio."""

    active = True
    direction = None
    yaw = None
    failed = False
    reason = 'sin datos de los sensores de distancia'
    lateral = 0.0


_HOLD_COMMAND = _HoldCommand()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except BaseException as exc:
        # Ctrl-C llega como KeyboardInterrupt o como ExternalShutdownException
        # según quién atienda la señal, pero se atrapa cualquier cosa a
        # propósito: si el nodo se muere por un motivo que no previmos, el dron
        # sigue armado en el aire igual y hay que bajarlo. Con un `except` más
        # angosto, un error inesperado se lo deja a PX4 y su failsafe, que según
        # la configuración puede disparar un RTL inesperado.
        node.land_on_shutdown()
        if not isinstance(exc, (KeyboardInterrupt,
                                rclpy.executors.ExternalShutdownException)):
            raise   # un Ctrl-C es una salida normal; cualquier otra cosa hay que verla
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
