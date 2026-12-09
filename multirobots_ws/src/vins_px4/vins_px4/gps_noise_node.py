#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import SensorGps
from sensor_msgs.msg import NavSatFix, NavSatStatus

class GPSNoiseNode(Node):
    def __init__(self):
        super().__init__('gps_noise_node')

        # Network policy
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriber to the GPS topic
        self.gps_sub = self.create_subscription(SensorGps, '/fmu/out/vehicle_gps_position', self.gps_callback, qos_profile)

        # Publisher for the noisy GPS data
        self.noisy_gps_pub = self.create_publisher(NavSatFix, 'noisy_gps', 10)

    def gps_callback(self, msg):
        # Creation of noisy navsat message
        noisy_msg = NavSatFix()
        noisy_msg.header.stamp = self.get_clock().now().to_msg()
        noisy_msg.header.frame_id = 'gps'

        if msg.fix_type >= SensorGps.FIX_TYPE_2D:
            noisy_msg.status.status = NavSatStatus.STATUS_FIX
        else:
            noisy_msg.status.status = NavSatStatus.STATUS_NO_FIX
        noisy_msg.status.service = NavSatStatus.SERVICE_GPS

        # Extraction of coordinates in the message
        noisy_msg.latitude = msg.latitude_deg
        noisy_msg.longitude = msg.longitude_deg
        noisy_msg.altitude = msg.altitude_msl_m

        # Add noise to the GPS data
        noisy_msg.position_covariance[0] = float(msg.eph) ** 2 # east variance
        noisy_msg.position_covariance[4] = float(msg.eph) ** 2 # north_variance
        noisy_msg.position_covariance[8] = float(msg.epv) ** 2 # vertical variance
        noisy_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

        self.noisy_gps_pub.publish(noisy_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GPSNoiseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    
if __name__ == '__main__':
    main()
