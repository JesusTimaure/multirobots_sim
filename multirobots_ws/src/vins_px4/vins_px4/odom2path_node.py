

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

class OdomToPathNode(Node):
	def __init__(self):
		super().__init__('odom_to_path_node')
		
		self.subscription = self.create_subscription(
			Odometry, '/model/x500_1/odometry', self.odom_callback, 10)
			
		self.publisher = self.create_publisher(
			Path, 'ground_truth_path', 10)
		
		# Timer for path publishing
		self.timer = self.create_timer(0.5, self.timer_callback)
		
		self.path_msg = Path()
	
	def odom_callback(self, msg):
		self.path_msg.header = msg.header
		
		pose_stamped = PoseStamped()
		pose_stamped.header = msg.header
		pose_stamped.header.frame_id = 'world'
		pose_stamped.pose = msg.pose.pose
		
		
		self.path_msg.poses.append(pose_stamped)
		
		if len(self.path_msg.poses) > 5000:
			self.path_msg.poses.pop(0)

	def timer_callback(self):
		if	len(self.path_msg.poses) > 0:
			self.publisher.publish(self.path_msg)
		
def main(args=None):
	rclpy.init(args=args)
	node = OdomToPathNode()
	rclpy.spin(node)
	node.destroy_node()
	rclpy.shutdown()

if __name__ == '__main__':
	main()


