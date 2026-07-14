#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import VehicleOdometry


class OdomTFBroadcaster(Node):
    def __init__(self):
        super().__init__('odom_tf_broadcaster')

        # PX4 publica en QoS BEST_EFFORT, hay que matchear o no llegan mensajes
        qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_ALL
)

        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscription = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos
        )

        self.get_logger().info('odom_tf_broadcaster iniciado, esperando /fmu/out/vehicle_odometry...')

    def odom_callback(self, msg: VehicleOdometry):
        t = TransformStamped()

        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        # PX4 entrega posición en NED (North-East-Down)
        # ROS/Foxglove esperan ENU (East-North-Up), hay que convertir
        t.transform.translation.x = float(msg.position[1])   # East  -> x
        t.transform.translation.y = float(msg.position[0])   # North -> y
        t.transform.translation.z = float(-msg.position[2])  # -Down -> Up = z

        # Orientación: PX4 entrega quaternion en frame FRD (Forward-Right-Down)
        q = msg.q  # [w, x, y, z] en NED
        t.transform.rotation.w = float(q[0])
        t.transform.rotation.x = float(q[2])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = float(-q[3])

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
