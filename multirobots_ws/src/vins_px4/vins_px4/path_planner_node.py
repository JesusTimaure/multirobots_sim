#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Float32
from scipy.interpolate import splprep, splev


from ompl import base as ob
from px4_planner_interface.action import ComputePath
from vins_px4.planner_core import OctomapCollisionModel, planning_problem

"""
ros2 run vins_px4 path_planner_server_node --ros-args -p octomap_path:=/home/multirobots/multirobots_ws/src/vins_px4/octomap_map/forest_ground_truth.bt

ros2 action seFnd_goal -f /drone_1/compute_path px4_planner_interface/action/ComputePath "{goal: {x: 15.0, y: -5.0, z: 5.0}, computation_time: 2.0}"
"""

class PathPlannerActionServer(Node):
    def __init__(self):
        super().__init__('path_planner_action_server')
        self.declare_parameter('octomap_path', '')
        self.declare_parameter('drone_radius', 0.40)
        self.declare_parameter('default_computation_time', 4.0)
        self.declare_parameter('treat_unknown_as_occupied', False)
        self.declare_parameter('exact_box_distance', False)
        self.declare_parameter('bounds_margin', 1.0)
        self.declare_parameter('frame_id', 'world')

        octomap_path = self.get_parameter('octomap_path').value
        if not octomap_path:
            raise RuntimeError("Parameter 'octomap_path' must be set to a valid .bt file path")
        
        self.drone_radius = self.get_parameter('drone_radius').value
        self.default_computation_time = self.get_parameter('default_computation_time').value
        self.treat_unknown_as_occupied = self.get_parameter('treat_unknown_as_occupied').value
        self.exact_box_distance = self.get_parameter('exact_box_distance').value
        self.bounds_margin = self.get_parameter('bounds_margin').value
        self.frame_id = self.get_parameter('frame_id').value

        self.get_logger().info(f'Loading Octomap from {octomap_path}')
        self.collision_model = OctomapCollisionModel(
            octomap_path,
            self.drone_radius,
            treat_unknown_as_occupied=self.treat_unknown_as_occupied,
            exact_box_distance=self.exact_box_distance
        )

        self.get_logger().info(
            f"Map loaded: resolution={self.collision_model.resolution:.3f} m"
            f"{len(self.collision_model.centers)} occupied voxels"
            f"safe distance={self.collision_model.safe_distance:.3f} m"
        )

        self._busy = False
        self.current_start_xyz = None

        self.pose_sub = self.create_subscription(Odometry, '/drone_1/global_odometry', self.pose_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/drone_1/planner_markers', 10)
        self.tree_pub = self.create_publisher(MarkerArray, '/drone_1/planner_edges_markers', 10)
        self.first_solution_pub = self.create_publisher(Float32, '/drone_1/pipeline_timing/first_solution_latency', 10)
        self._action_server = ActionServer(
            self,
            ComputePath,
            'compute_path',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

    def pose_callback(self, msg):
        p = msg.pose.pose.position
        self.current_start_xyz = (p.x, p.y, p.z)

    def goal_callback(self, goal_request):
        # Pre-emptively evaluate if the start/goal points are valid
        self.get_logger().info('Validating new path planning request')
        if self._busy:
            self.get_logger().warn('Rejecting goal. A planning request is being executed')
            return GoalResponse.REJECT

        if self.current_start_xyz is None:
            self.get_logger().error('Rejected: no current positiion received from odometry yet')
            return GoalResponse.REJECT
        
        start_xyz = self.current_start_xyz
        goal_xyz = (goal_request.goal.x, goal_request.goal.y, goal_request.goal.z)

        if not self.collision_model.is_state_valid(start_xyz):
            self.get_logger().warn(f'Rejecting goal: Current position {start_xyz} is not a collision-free state')
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT
    
    def cancel_callback(self, goal_handle):
        self.get_logger().info(
            "Cancel rquest received"
        )
        return CancelResponse.ACCEPT
    
    def execute_callback(self, goal_handle):
        self._busy = True
        try:
            return self._execute(goal_handle)
        finally:
            self._busy = False
    
    def _execute(self, goal_handle):
        req = goal_handle.request
        goal_time = Time.from_msg(req.goal_timestamp)

        start_xyz = self.current_start_xyz
        goal_xyz = (req.goal.x, req.goal.y, req.goal.z)

        if not self.collision_model.is_state_valid(goal_xyz):
            self.get_logger().warn(f'Aborting: goal {goal_xyz} is not a collision free state')
            goal_handle.abort()
            result = ComputePath.Result()
            result.success = False
            result.message = f'Goal {goal_xyz} collides with an obstacle. Waiting for a new goal.'
            return result

        computation_time_req = float(req.computation_time)
        if computation_time_req > 0.0:
            active_computation_time = computation_time_req
        else:
            self.get_logger().warn(
                f"Requested planning time of {computation_time_req} is invalid"
                f"Falling back to default planning time of {self.default_computation_time} s"
            )
            active_computation_time = self.default_computation_time

        result = ComputePath.Result()

        feedback = ComputePath.Feedback()
        feedback.status = (
            f'Planning from {start_xyz} to {goal_xyz},'
            f'Budget {computation_time_req:.1f} s'
        )
        goal_handle.publish_feedback(feedback)

        ss = planning_problem(
            self.collision_model,
            start_xyz,
            goal_xyz,
            self.bounds_margin
        )

        first_solution_time = None
        slice_duration = 0.05
        elapsed_total = 0.0
        pd = ss.getProblemDefinition()
        status = None

        while elapsed_total < active_computation_time:
            this_slice = min(slice_duration, active_computation_time - elapsed_total)
            status = ss.solve(this_slice)
            elapsed_total += this_slice

            if first_solution_time is None and pd.hasSolution():
                first_solution_time = self.get_clock().now()
                elapsed = (first_solution_time - goal_time).nanoseconds / 1e9
                self.first_solution_pub.publish(Float32(data=elapsed))
                self.get_logger().info(f'First feasible path found {elapsed:.3f} s after goal received')

        pd = ob.PlannerData(ss.getSpaceInformation())
        ss.getPlannerData(pd)

        tree_edges = []

        try:
            edge_list = ob.vectorUint()
            use_legacy_vector = True
        except AttributeError:
            use_legacy_vector = False

        for i in range(pd.numVertices()):
            v = pd.getVertex(i)
            if v is None or v.getState() is None:
                continue

            v_state = v.getState()
            p1 = (v_state[0], v_state[1], v_state[2])

            if use_legacy_vector:
                num_edges = pd.getEdges(i, edge_list)
                for j in range(num_edges):
                    c = pd.getVertex(edge_list[j])
                    if c is not None and c.getState() is not None:
                        c_state = c.getState()
                        p2 = (c_state[0], c_state[1], c_state[2])
                        tree_edges.append((p1, p2))
            else:
                children = pd.getEdges(i)
                if isinstance(children, list):
                    for child_idx in children:
                        c = pd.getVertex(child_idx)
                        if c is not None and c.getState() is not None:
                            c_state = c.getState()
                            p2 = (c_state[0], c_state[1], c_state[2])
                            tree_edges.append((p1, p2))

        self.publish_tree_markers(tree_edges)
        
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            result.message = 'Canceled by client'
            return result
        
        if status.getStatus() != ob.PlannerStatus.EXACT_SOLUTION:
            goal_handle.abort()
            result.success = False
            result.message = f'No exact solution found ({status.asString()})'
            return result
        
        # Simplification of raw path
        ss.simplifySolution()
        path = ss.getSolutionPath()

        # Extraction of minimal raw waypoints
        raw_waypoints = []
        for i in range(path.getStateCount()):
            s = path.getState(i)
            raw_waypoints.append([s[0], s[1], s[2]])
        raw_waypoints = np.array(raw_waypoints)

        # B-Spline
        final_waypoints = raw_waypoints

        if len(raw_waypoints) >= 3:
            try:
                _, idx = np.unique(raw_waypoints, axis=0, return_index=True)
                unique_waypoints = raw_waypoints[np.sort(idx)]
                num_unique = len(unique_waypoints)

                if num_unique >= 3: # Check if there are at least 3 unique waypoints
                    # Dynamically set spline degree: k=3 for 4+ points, k=2 for exactly 3 points
                    spline_degree = 3 if num_unique >= 4 else 2

                    # Try tighter smoothing until a collision-freepath is found
                    for s_val in [2.0, 1.0, 0.5, 0.2, 0.0]:
                        # Fit a 3D B-spline using the dynamic degree
                        tck, u = splprep(
                            [unique_waypoints[:, 0], unique_waypoints[:, 1], unique_waypoints[:, 2]],
                            s=s_val, k=spline_degree
                        )

                        # Densely sample the spline (10 points per waypoint segment)
                        u_new = np.linspace(0, 1.0, len(unique_waypoints)*10)
                        x_smooth, y_smooth, z_smooth =  splev(u_new, tck)
                        smooth_waypoints = np.vstack((x_smooth, y_smooth, z_smooth)).T

                        # Validation of the spline to check if it's obstacle free
                        spline_is_safe = True
                        for pt in smooth_waypoints:
                            if not self.collision_model.is_state_valid(pt):
                                spline_is_safe = False
                                self.get_logger().warn(f'Smoothing level of {s_val} failed, trying tighter')
                                break
                        if spline_is_safe:
                            final_waypoints = smooth_waypoints
                            self.get_logger().info(f'Successfully generated collision-free B-spline path with (s={s_val})')
                            break

                    else:
                        self.get_logger().warn(
                            'No smoothing level produced a collision free path. Using raw RRT* path'
                        )

            except Exception as e:
                self.get_logger().error(f'Spline interpolation failed: {e}. Falling back to raw path')

        ros_path = Path()
        ros_path.header.frame_id = self.frame_id
        ros_path.header.stamp = self.get_clock().now().to_msg()

        waypoints_for_rviz = []

        for pt in final_waypoints:
            pose = PoseStamped()
            pose.header = ros_path.header
            pose.pose.position.x = float(pt[0])
            pose.pose.position.y = float(pt[1])
            pose.pose.position.z = float(pt[2])
            pose.pose.orientation.w = 1.0
            ros_path.poses.append(pose)

            waypoints_for_rviz.append((pt[0], pt[1], pt[2]))

        self.publish_rviz_markers(start_xyz, goal_xyz, waypoints_for_rviz)

        goal_handle.succeed()
        result.success = True
        result.message = f"Found path with {len(ros_path.poses)} waypoints."
        result.path = ros_path
        return result
    
    def publish_rviz_markers(self, start_xyz, goal_xyz, waypoints):
        marker_array = MarkerArray()
        timestamp = self.get_clock().now().to_msg()

        # Start marker (Green Sphere)
        start_marker = Marker()
        start_marker.header.frame_id = self.frame_id
        start_marker.header.stamp = timestamp
        start_marker.ns = 'planning_request'
        start_marker.id = 0
        start_marker.type = Marker.SPHERE
        start_marker.action = Marker.ADD
        start_marker.pose.position.x = float(start_xyz[0])
        start_marker.pose.position.y = float(start_xyz[1])
        start_marker.pose.position.z = float(start_xyz[2])
        start_marker.scale.x = self.drone_radius * 2
        start_marker.scale.y = self.drone_radius * 2
        start_marker.scale.z = self.drone_radius * 2
        start_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.8)
        marker_array.markers.append(start_marker)

        # Goal marker (Red Sphere)
        goal_marker = Marker()
        goal_marker.header.frame_id = self.frame_id
        goal_marker.header.stamp = timestamp
        goal_marker.ns = 'planning_request'
        goal_marker.id = 1
        goal_marker.type = Marker.SPHERE
        goal_marker.action = Marker.ADD
        goal_marker.pose.position.x = float(goal_xyz[0])
        goal_marker.pose.position.y = float(goal_xyz[1])
        goal_marker.pose.position.z = float(goal_xyz[2])
        goal_marker.scale.x = self.drone_radius * 2
        goal_marker.scale.y = self.drone_radius * 2
        goal_marker.scale.z = self.drone_radius * 2
        goal_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.8)
        marker_array.markers.append(goal_marker)

        # Path Marker (Blue line strip)
        if waypoints:
            path_marker= Marker()
            path_marker.header.frame_id = self.frame_id
            path_marker.header.stamp = timestamp
            path_marker.ns = 'compute_path'
            path_marker.id = 2
            path_marker.type = Marker.LINE_STRIP
            path_marker.action = Marker.ADD
            path_marker.scale.x = 0.05
            path_marker.color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0)

            for pt in waypoints:
                path_point = Point(x=float(pt[0]), y=float(pt[1]), z=float(pt[2]))
                path_marker.points.append(path_point)

            marker_array.markers.append(path_marker)

        self.marker_pub.publish(marker_array)
    
    def publish_tree_markers(self, tree_edges):
        # Publishes the raw RRT* search edges
        if not tree_edges:
            return
        
        marker_array = MarkerArray()
        tree_marker = Marker()
        tree_marker.header.frame_id = self.frame_id
        tree_marker.header.stamp = self.get_clock().now().to_msg()
        tree_marker.ns = 'planner_tree'
        tree_marker.id = 3
        tree_marker.type = Marker.LINE_LIST
        tree_marker.action = Marker.ADD
        tree_marker.scale.x = 0.02
        tree_marker.color = ColorRGBA(r=0.7, g=0.7, b=0.0, a=0.2)
        for p1, p2 in tree_edges:
            tree_marker.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])))
            tree_marker.points.append(Point(x=float(p2[0]), y=float(p2[1]), z=float(p2[2])))
        
        marker_array.markers.append(tree_marker)
        self.tree_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerActionServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
