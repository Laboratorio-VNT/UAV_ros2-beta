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
from uav_msgs.msg import MissionStatus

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
}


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

        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_vehicle_status, px4_qos)

        self.create_service(Trigger, '/mission/start', self._srv_start)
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
            clear_hold=self.get_parameter('avoid.clear_hold').value,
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
        self.declare_parameter('avoid.bypass_distance', 3.0)
        self.declare_parameter('avoid.max_detour', 25.0)
        self.declare_parameter('avoid.clear_hold', 0.7)
        self.declare_parameter('avoid.front_cone_deg', 40.0)
        self.declare_parameter('avoid.preferred_side', 'right')
        self.declare_parameter('avoid.sensor_timeout', 1.0)
        self.declare_parameter('avoid.hold_on_sensor_loss', True)
        self.declare_parameter('avoid.on_failure', 'return')  # 'return' | 'hold'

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
        self._start_mission()
        response.success = True
        response.message = f'misión iniciada con {len(self._waypoints)} waypoints'
        return response

    def _srv_pause(self, request, response):
        if self._state not in (MissionStatus.STATE_NAVIGATE, MissionStatus.STATE_AVOID,
                               MissionStatus.STATE_TAKEOFF, MissionStatus.STATE_RETURN):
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
    def _start_mission(self):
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
        self._enter(MissionStatus.STATE_ARMING, 'armando y entrando en OFFBOARD')

    def _enter(self, state, message):
        if state != self._state:
            self.get_logger().info(f'{STATE_NAMES[self._state]} -> {STATE_NAMES[state]}: {message}')
        self._state = state
        self._message = message

    def _loop(self):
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
                        f'despegando a {self.get_parameter("takeoff_altitude").value:.1f} m')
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

    def _step_takeoff(self):
        altitude = self.get_parameter('takeoff_altitude').value
        target = (self._home[0], self._home[1], -altitude)
        self._move_carrot_vertical(target[2])
        self._move_carrot_horizontal(target, self.get_parameter('cruise_speed').value)
        if abs(self._position[2] - target[2]) <= self.get_parameter('acceptance_radius').value:
            self._enter(MissionStatus.STATE_NAVIGATE, 'rumbo al waypoint 0')

    def _step_navigate(self, avoid_cmd):
        target = self._waypoints[self._wp_index]
        self._fly_towards(target, avoid_cmd)

        if self._avoid_active:
            return  # mientras esquiva no se cuenta el waypoint como alcanzado

        if self._distance_to(target) <= self.get_parameter('acceptance_radius').value:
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
        speed = self.get_parameter('cruise_speed').value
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

    def _hold_position(self):
        self._freeze_carrot_horizontal()

    # ------------------------------------------------------------------
    # Evasión
    # ------------------------------------------------------------------
    def _evaluate_avoidance(self):
        if not self._avoid_enabled or self._state not in (
                MissionStatus.STATE_NAVIGATE, MissionStatus.STATE_AVOID, MissionStatus.STATE_RETURN):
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

        target = (self._waypoints[self._wp_index] if self._state != MissionStatus.STATE_RETURN
                  else (self._home[0], self._home[1], self._carrot[2]))
        bearing = bearing_between(self._position[:2], target[:2])
        cmd = self._planner.update(now, self._position[:2], bearing, self._monitor)

        self._avoid_active = cmd.active
        self._avoid_reason = cmd.reason
        self._avoid_lateral = cmd.lateral

        if cmd.failed:
            on_failure = self.get_parameter('avoid.on_failure').value
            self.get_logger().error(f'la maniobra de esquive no prosperó: {cmd.reason}')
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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        # Las dos son la misma situación (Ctrl-C) según quién atienda la señal;
        # en ambos casos hay que bajar el dron antes de irse.
        node.land_on_shutdown()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
