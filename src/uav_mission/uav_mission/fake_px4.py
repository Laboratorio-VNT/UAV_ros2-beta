#!/usr/bin/env python3
"""PX4 + Unreal de mentira, para probar `mission_node` sin levantar nada.

No forma parte del vuelo real: es una herramienta de prueba. Simula lo mínimo
que `mission_node` necesita para creer que está volando:

- un dron que persigue el setpoint de posición con velocidad limitada,
- las respuestas de PX4 a ARM y DO_SET_MODE,
- sensores `Range` haciendo ray-cast contra una pared recta.

Sirve para verificar una misión (y sobre todo el esquive) en segundos, sin
Unreal, sin GPU y sin riesgo. Lo que **no** simula es la física real, la
latencia del uXRCE-DDS ni los preflight checks de PX4: que una misión ande acá
no garantiza que ande en la simulación completa, pero que se rompa acá es
garantía de que se va a romper allá.

    ros2 run uav_mission fake_px4
    ros2 run uav_mission mission_node --ros-args --params-file mi_mision.yaml
    ros2 service call /mission/start std_srvs/srv/Trigger
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Range

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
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
        self.pub_pos = self.create_publisher(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position', qos)
        self.pub_status = self.create_publisher(
            VehicleStatus, '/fmu/out/vehicle_status', qos)
        self.range_pubs = {
            name: self.create_publisher(Range, f'/airsim_node/PX4/distance/{name}', 10)
            for name, _ in self.sensors
        }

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

        self.get_logger().info(
            f'fake_px4: pared en norte={self.wall_n} m, este {self.wall_e_min}..{self.wall_e_max}')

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

        for name, bearing_deg in self.sensors:
            rng = Range()
            rng.header.stamp = self.get_clock().now().to_msg()
            rng.min_range, rng.max_range = 0.2, self.max_range
            rng.range = self._raycast(self.yaw + math.radians(bearing_deg))
            self.range_pubs[name].publish(rng)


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
