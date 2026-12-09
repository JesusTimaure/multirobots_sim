#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from px4_msgs.msg import VehicleOdometry

class VINSPX4Bridge(Node):
	def __init__(self):
		super().__init__('vins_px4_bridge')
		
		#QoSProfile is needed by PX4 MicroXRCE-DDS middleware
		px4_qos = QoSProfile(
			reliability=ReliabilityPolicy.BEST_EFFORT,
			durability=DurabilityPolicy.VOLATILE,
			history=HistoryPolicy.KEEP_LAST,
			depth=1
		)
		"""
		Subscriber to the VINS estimator pose output (ENU world / FLU body)
		/odometry topic provides the position and velocity in ENU world frame
		/odometry topic provides the attitude of the body, how is rotated with respect to the world. This is the quaternion for rotation from FLU to ENU frame
		"""
		self.odom_sub = self.create_subscription(Odometry, 'global_odometry', self.odometry_callback, 10)
		"""
		Publisher of visual odometry to PX4 (NED world / FRD body)
		Publish to the PX4 the UAV's position and velocity and NED world frame alongside the orientation as the quaternion for rotation in FRD frame to NED frame
		"""
		self.vio_pub = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', px4_qos)	
		self.rviz_pub = self.create_publisher(Odometry, '/vins_px4_bridge/vis_ned_odom', 10)
		self.delay_pub = self.create_publisher(Float32, 'ev_delay', 10)
		
			
		#Precomputed quaternion for rotation of vector from ENU -> NED frame
		self.q_NED_ENU = np.array([0.0, np.sqrt(2.0)/2.0, np.sqrt(2.0)/2.0, 0.0])
		
		#Precomputed quaternion for rotation of vector FRD -> FLU body frame
		#Involves a 180° rotation around the forward x axis
		self.q_FLU_FRD = np.array([0.0, -1.0, 0.0, 0.0])
		
		#Logger information
		self.get_logger().info(
			'VINS-Fuion -> PX4 bridge initialized\n'
			'Subscribing: /odometry\n'
			'Publishing: /fmu/in/vehicle_visual_odometry'
		)
		
	#Methods for quaternion arithmetic and frame conversion
	@staticmethod
	def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
		w1, x1, y1, z1 = q1
		w2, x2, y2, z2 = q2
		return np.array([
			w1*w2 - x1*x2 - y1*y2 - z1*z2,
			w1*x2 + x1*w2 + y1*z2 - z1*y2,
			w1*y2 - x1*z2 + y1*w2 + z1*x2,
			w1*z2 + x1*y2 - y1*x2 + z1*w2
		])
		
	@staticmethod
	def quat_normalize(q: np.ndarray) -> np.ndarray:
		norm = np.linalg.norm(q)
		if norm < 1e-10:
			return np.array([1.0, 0.0, 0.0, 0.0])
		return q / norm
		
	#Methods for frame conversion
	@staticmethod
	def position_enu_to_ned(x: float, y: float, z: float):
		"""
		x_NED = y_ENU
		y_NED = x_ENU
		z_NED = -z_ENU
		"""
		return y, x, -z
	
	def quat_enu_flu_to_ned_frd(self, q_w, q_x, q_y, q_z) -> np.ndarray:
		"""
		VINS will output the quaternion q_ENU_FLU (rotates from FLU body frame to ENU body frame)
		PX4 needs the quaternion for rotation q_NED_FRD (rotates from FRD body frame to NED body frame) because this quaternion describes it's orientation with respect to the NED world frame and it must be computed via quaternion multiplication
		Nomenclature for quaterion multiplication (left is target frame / right is source frame)
		q_NED_FRD = q_NED_ENU ⊗ q_ENU_FLU ⊗ q_FLU_FRD
		"""
		q_ENU_FLU = np.array([q_w, q_x, q_y, q_z])
		q_NED_FLU = self.quat_multiply(self.q_NED_ENU, q_ENU_FLU)
		q_NED_FRD = self.quat_multiply(q_NED_FLU, self.q_FLU_FRD)
		return self.quat_normalize(q_NED_FRD)
		
	#Subscription callback when receiving a pose message
	def odometry_callback(self, msg:Odometry):
		#Extraction of ENU position
		x_enu = msg.pose.pose.position.x
		y_enu = msg.pose.pose.position.y
		z_enu = msg.pose.pose.position.z
		
		#Extraction of q_ENU_FLU orientation quaternion
		q_w = msg.pose.pose.orientation.w
		q_x = msg.pose.pose.orientation.x
		q_y = msg.pose.pose.orientation.y
		q_z = msg.pose.pose.orientation.z
		
		#Extractin of ENU velocity
		vx_enu = msg.twist.twist.linear.x
		vy_enu = msg.twist.twist.linear.y
		vz_enu = msg.twist.twist.linear.z
		
		#Conversion of position from ENU -> NED frame
		x_ned, y_ned, z_ned = self.position_enu_to_ned(x_enu, y_enu, z_enu)
		
		#Conversion of rotation quaternion for orientation (q_ENU_FLU) -> (q_NED_FRD)
		q_ned_frd = self.quat_enu_flu_to_ned_frd(q_w, q_x, q_y, q_z)
		
		#Conversion of velocity ENU -> NED
		vx_ned, vy_ned, vz_ned = self.position_enu_to_ned(vx_enu, vy_enu, vz_enu)
		
		#Build the vehicle odometry message for the PX4
		vio_msg = VehicleOdometry()
		timestamp_us = self.get_clock().now().nanoseconds // 1000
		sample_us = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds // 1000
		
		vio_msg.timestamp = timestamp_us
		vio_msg.timestamp_sample = sample_us
		
		vio_msg.pose_frame = VehicleOdometry.POSE_FRAME_NED
		vio_msg.position = [float(x_ned), float(y_ned), float(z_ned)]
	
		vio_msg.q = [
			float(q_ned_frd[0]),
			float(q_ned_frd[1]),
			float(q_ned_frd[2]),
			float(q_ned_frd[3]),
		]
		
		vio_msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
		vio_msg.velocity = [float('nan')] * 3
		
		#Covariance values for the message. Must be tuned. We can start conservative with large values so we are not overconfident of the VIO system
		vio_msg.position_variance = [0.1, 0.1 , 0.2]
		vio_msg.orientation_variance = [0.01, 0.01 , 0.04]
		vio_msg.velocity_variance = [0.1, 0.1 , 0.1]
		
		vio_msg.quality = 1
		self.vio_pub.publish(vio_msg)
		
		vis_msg = Odometry()
		vis_msg.header.stamp = self.get_clock().now().to_msg()
		vis_msg.header.frame_id = 'world'
		vis_msg.child_frame_id = 'body'
		vis_msg.pose.pose.position.x = x_ned
		vis_msg.pose.pose.position.y = y_ned
		vis_msg.pose.pose.position.z = z_ned
		
		vis_msg.pose.pose.orientation.w = q_ned_frd[0]
		vis_msg.pose.pose.orientation.x = q_ned_frd[1]
		vis_msg.pose.pose.orientation.y = q_ned_frd[2]
		vis_msg.pose.pose.orientation.z = q_ned_frd[3]
		
		self.rviz_pub.publish(vis_msg)

		delay_ms = (self.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds / 1e6
		self.delay_pub.publish(Float32(data=delay_ms))
		
def main(args=None):
	rclpy.init(args=args)
	node = VINSPX4Bridge()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()

if __name__ == '__main__':
	main()


