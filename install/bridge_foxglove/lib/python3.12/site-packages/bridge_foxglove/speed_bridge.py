#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleOdometry
import math


class SpeedBridge(Node):
    def __init__(self):
        super().__init__('speed_bridge')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_ALL
        )

        self.publisher = self.create_publisher(Float32, '/drone/speed', 10)

        self.subscription = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos
        )

        self.get_logger().info('speed_bridge iniciado, esperando /fmu/out/vehicle_odometry...')

    def odom_callback(self, msg: VehicleOdometry):
        vx, vy, vz = msg.velocity[0], msg.velocity[1], msg.velocity[2]
        speed = math.sqrt(vx**2 + vy**2 + vz**2)

        speed_msg = Float32()
        speed_msg.data = float(speed)
        self.publisher.publish(speed_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SpeedBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

