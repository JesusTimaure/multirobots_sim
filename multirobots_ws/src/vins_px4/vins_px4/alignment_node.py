#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
import tf_transformations
import numpy as np


class VinsWorldAligner(Node):
    def __init__(self):
        super().__init__('vins_world_aligner')

        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('vins_world_frame', 'vins_world')
        self.declare_parameter('vins_odom_topic', 'odometry')
        self.declare_parameter('skip_initial_messages', 20)

        self.world_frame = self.get_parameter('world_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.vins_world_frame = self.get_parameter('vins_world_frame').value
        self.vins_odom_topic = self.get_parameter('vins_odom_topic').value
        self.skip_messages = self.get_parameter('skip_initial_messages').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_broadcaster = StaticTransformBroadcaster(self)

        self.msg_counter = 0
        self.aligned = False

        self.sub = self.create_subscription(Odometry, self.vins_odom_topic, self.odom_callback, 10)

        self.get_logger().info(
            f'Waiting to align {self.vins_world_frame} to {self.world_frame}. '
            f'Will skip first {self.skip_messages} odometry messages for stability...')

    def odom_callback(self, msg: Odometry):
        if self.aligned:
            return
           
        self.msg_counter += 1
        if self.msg_counter < self.skip_messages:
            return

        # T_vinsworld_body: pose of body in VINS's vins_world frame
        p_vins = np.array([
        	msg.pose.pose.position.x,
        	msg.pose.pose.position.y,
        	msg.pose.pose.position.z
        ])
        
        q_vins = np.array([
        	msg.pose.pose.orientation.x,
        	msg.pose.pose.orientation.y,
        	msg.pose.pose.orientation.z,
        	msg.pose.pose.orientation.w,
        ])

        # T_world_base: ground-truth pose of base_link in Gazebo's world frame
        try:
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            tf_world_base = self.tf_buffer.lookup_transform(
                self.world_frame,
                self.base_frame,
                stamp,
                timeout=rclpy.duration.Duration(seconds=0.2))
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f'TF lookup failed, retrying: {e}')
            return
        
        p_world = np.array([
            tf_world_base.transform.translation.x,
            tf_world_base.transform.translation.y,
            tf_world_base.transform.translation.z
        ])
        
        q_world = np.array([
            tf_world_base.transform.rotation.x,
            tf_world_base.transform.rotation.y,
            tf_world_base.transform.rotation.z,
            tf_world_base.transform.rotation.w
        ])
        
        # Yaw offset
        _, _, yaw_vins = tf_transformations.euler_from_quaternion(q_vins)
        _, _, yaw_world = tf_transformations.euler_from_quaternion(q_world)
        yaw_offset = yaw_world - yaw_vins
        
        q_offset = tf_transformations.quaternion_from_euler(0.0, 0.0, yaw_offset)
        R_offset = tf_transformations.quaternion_matrix(q_offset)[0:3, 0:3]
        
        t_offset = p_world - np.dot(R_offset, p_vins)
        
        self.publish_static_tf(t_offset, q_offset)
        self.aligned = True

        self.get_logger().info(
            f'\n--- Alignment Successful ---\n'
            f'Published static TF: {self.world_frame} -> {self.vins_world_frame}\n'
            f'Translation: X: {t_offset[0]:.3f}, Y: {t_offset[1]:.3f}, Z: {t_offset[2]:.3f}\n'
            f'Yaw Offset: {np.degrees(yaw_offset):.2f} degrees'
        )

    def publish_static_tf(self, trans, quat):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.world_frame
        t.child_frame_id = self.vins_world_frame
        
        t.transform.translation.x = float(trans[0])
        t.transform.translation.y = float(trans[1])
        t.transform.translation.z = float(trans[2])
        
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.static_broadcaster.sendTransform(t)

def main():
    rclpy.init()
    node = VinsWorldAligner()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
