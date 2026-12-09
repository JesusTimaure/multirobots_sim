#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import DebugValue
from std_msgs.msg import Float32

class CBFQP_TimerNode(Node):
    def __init__(self):
        super().__init__('cbfqp_timer_node')

        #QoSProfile is needed by PX4 MicroXRCE-DDS middleware
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber to the /fmu/out/debug_value topic
        self.solve_time_sub = self.create_subscription(
            DebugValue,
            'fmu/out/debug_value',
            self.solve_time_callback,
            px4_qos
        )

        # Publisher of the solve time
        self.solve_time_pub = self.create_publisher(Float32, 'cbf_solve_time', 10)
        self.run_time_pub = self.create_publisher(Float32, 'cbf_run_time', 10)

    def solve_time_callback(self, msg: DebugValue):
        debug_msg = DebugValue()
        debug_msg.timestamp = msg.timestamp
        debug_msg.ind = msg.ind
        debug_msg.value = msg.value 

        if msg.ind == 0:
            self.solve_time_pub.publish(Float32(data=debug_msg.value))
            #self.get_logger().info(f'Published SolveTime: {debug_msg.value} at timestamp: {debug_msg.timestamp}')
        elif msg.ind == 1:
            self.run_time_pub.publish(Float32(data=debug_msg.value))
            #self.get_logger().info(f'Published RunTime: {debug_msg.value} at timestamp: {debug_msg.timestamp}')

def main(args=None):
    rclpy.init(args=args)
    node = CBFQP_TimerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
