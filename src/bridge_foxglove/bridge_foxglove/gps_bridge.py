#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from px4_msgs.msg import SensorGps


class GpsBridge(Node):
    def __init__(self):
        super().__init__('gps_bridge')

        qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5
)

        self.publisher = self.create_publisher(NavSatFix, '/fmu/out/gps_navsatfix', 10)

        self.subscription = self.create_subscription(
            SensorGps,
            '/fmu/out/vehicle_gps_position',
            self.gps_callback,
            qos
        )

        self.get_logger().info('gps_bridge iniciado, esperando /fmu/out/vehicle_gps_position...')

    def gps_callback(self, msg: SensorGps):
        out = NavSatFix()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'

        out.status.status = NavSatStatus.STATUS_FIX
        out.status.service = NavSatStatus.SERVICE_GPS

        # PX4 entrega lat/lon en 1e-7 grados, altitud en mm
        out.latitude = msg.latitude_deg
        out.longitude = msg.longitude_deg
        out.altitude = msg.altitude_msl_m

        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GpsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
