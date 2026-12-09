#!/usr/bin/env python3
"""
ROS 2 node that integrates PX4 Offboard control with a Ruckig-powered
Pure Pursuit trajectory generator.

It handles:
-PX4 Heartbeat to keep the Quacopter in OffboardControlMode
-Arming of the drone and Offboard mode engagement
-The path request to a path planner (Informed RRT*) acting as an action server
-50 Hz Sliding Window for the Pure Pursuit approach
-ENU -> NED frame convertion to feed the controller references in position, velocity and acceleration

"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
from ruckig import InputParameter, OutputParameter, Result, Ruckig

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from px4_msgs.msg import TrajectorySetpoint, VehicleOdometry, OffboardControlMode, VehicleCommand, VehicleStatus, VehicleCommandAck, DebugValue
from std_msgs.msg import Float32
from rclpy.action import ActionClient
from px4_planner_interface.action import ComputePath

class TrajectoryGeneratorOffboard(Node):
    def __init__(self):
        super().__init__('trajectory_generator_offboard_tracker')

        '''Tuning parameters'''
        self.control_rate = 50.0 # Hz Defines rate in which control loop is run 50 Hz is the sampling rate of the controller's outer loop
        self.dt = 1.0 / self.control_rate # These will be the time steps for Ruckig's trajectory generator
        self.lookahead_dist = 3.0 # The lookahead target for trajectory generator is this meters ahead of the drone's current position
        self.braking_dist = 5.0
        self.cruise_speed = 2.5 # Desired speed along the path

        '''Parameters for the request to the action server. Can be overwritten when launching the node'''
        self.goal_x = self.declare_parameter('goal_x', 15.0).value
        self.goal_y = self.declare_parameter('goal_y', 0.0).value
        self.goal_z = self.declare_parameter('goal_z', 5.0).value
        self.computation_time = self.declare_parameter('computation_time', 2.0).value

        '''Autonomous takeoff parameters'''
        self.takeoff_altitude = self.declare_parameter('takeoff_altitude', 3.0).value
        self.takeoff_pos = None # It sill store the takeoff pose
        self.goal_received = False # Boolean flag to detect whether or not a goal has arrived
        self.goal_failed = False # Boolean flag to determine if the request of the path failed

        '''Kinematic Limits for trajectory generation. Must be below the PX4 controller's saturation limits'''
        self.max_vel = [5.0, 5.0, 3.0]
        self.max_accel = [5.0, 5.0, 4.0]
        self.max_jerk = [4.0, 4.0, 4.0]

        '''Ruckig instance with 3 DoF and operating at self.dt time step'''
        self.ruckig = Ruckig(3, self.dt)
        # Initialize the input and output parameters of Ruckig
        self.inp = InputParameter(3) # Holds the current state of the drone and the target state towards which a trajectory will be generated
        self.out = OutputParameter(3) # Holds Ruckig mathematical results, holds the trajectory setpoint the drone must command in the nest time step

        '''Loading the kinematics limits into Ruckig InputParameter object'''
        self.inp.max_velocity = self.max_vel
        self.inp.max_acceleration = self.max_accel
        self.inp.max_jerk = self.max_jerk

        '''Tracking states'''
        self.global_path = None
        self.drone_pos = None
        self.drone_vel = None
        self.drone_yaw = 0.0

        '''Parameters for orthogonal projection on the path'''
        self.proj_seg_idx = 0
        self.last_s_current = 0.0

        '''Mismatch watchdog'''
        self.mismatch_pos_thresh = 2.0 # Max allowed drift between real position and Ruckig's position
        self.mismatch_vel_thresh = 1.0 # Max allowed velocity drift between real velocity and Ruckig's velocity
        self.mismatch_hold_cycles = 50
        self.mismatch_counter = 0 # State variable to track persitent error

        '''Along-path correction'''
        self.target_bias_gain = 0.3
        self.target_bias_deadband = 0.10
        self.target_bias_ramp_width = 0.10
        self.target_bias_max = self.mismatch_pos_thresh

        '''Initialized the tracking of the last calculated mathematical state produced by Ruckig'''
        self.current_cmd_pos = np.zeros(3)
        self.current_cmd_vel = np.zeros(3)
        self.current_cmd_acc = np.zeros(3)
        self.is_ruckig_initialized = False # Flag for initialization of trajectory generator to synchronize Ruckig's starting position and drone's position
        self._last_traj_dur = None

        self.offboard_setpoint_counter = 0 # Counter for the stream of setpoints to the PX4 so it can be set in Offboard mode
        self.path_requested = False # Flag for path request to check if the action server has been called

        '''Handling goal changes during flight'''
        self.hold_pos = None # Current position the drone must hold when recomputing the path
        self.goal_request_id = 0 # Each new goal received will have an ID associated with it
        self.current_goal_handle = None # Handle of the in-flight ComputePath goal, so it can be cancelled if a new target goal is received

        '''PX4 quadcopter flags, counters and states for state machine'''
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX # Stores the drone state and flight mode
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED # Stores information if the drone is armed or not
        self.pre_flight_checks_pass = False
        self.latest_disarming_reason = 0 # Stores the failsafe reason, why the dronemight have failed or shut down
        self.reboot_cmd_sent = False
        self.was_engaged = False # Flag for detection if the drone drops out of Offboard mode mid-flight

        '''Time and retry logic'''
        self.last_mode_cmd_time = self.get_clock().now()
        # TO ensure node waits one second before sending another mode-switch command
        self.mode_cmd_retry_period = Duration(seconds=1.0)

        '''ROS 2 Interfaces'''
        # Network policy
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # Action client requesting the path
        self.path_action_client = ActionClient(self, ComputePath, '/drone_1/compute_path')

        # ROS 2 Subscribers for reception of drone's odometry and status. Also reception of new goal by user
        self.odom_sub = self.create_subscription(VehicleOdometry, '/px4_1/fmu/out/vehicle_odometry', self.odom_callback, qos_profile)
        self.status_sub = self.create_subscription(VehicleStatus, '/px4_1/fmu/out/vehicle_status_v1', self.status_callback, qos_profile)
        self.goal_sub = self.create_subscription(Point, '/drone_1/new_goal', self.new_goal_callback, 10)
        self.px4_echo_sub = self.create_subscription(DebugValue, '/px4_1/fmu/out/debug_value', self.px4_echo_callback, qos_profile)
        self.first_setpoint_timestamp_us = None
        

        # ROS 2 Publishers
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/px4_1/fmu/in/trajectory_setpoint', qos_profile) # To publish trajectory setpoint computed by Ruckig
        self.ocm_pub = self.create_publisher(OffboardControlMode, '/px4_1/fmu/in/offboard_control_mode', qos_profile) # To publish Offboard Control Mode heartbeat at self.rate
        self.cmd_pub = self.create_publisher(VehicleCommand, '/px4_1/fmu/in/vehicle_command', qos_profile) # To publish Vehicle commands, as setting the drone in Offboard Control mode
        self.traj_rviz_pub = self.create_publisher(Path, '/drone_1/predicted_trajectory', 10)
        self.path_ready_pub = self.create_publisher(Float32, '/drone_1/pipeline_timing/path_ready_latency', 10)
        self.first_setpoint_pub = self.create_publisher(Float32, '/drone_1/pipeline_timing/first_setpoint_latency', 10)

        '''Timer for control loop'''
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Ruckig Offboard Tracker Initialized. Waiting for odometry...')

    def new_goal_callback(self, msg):
        '''Callback that updates the new goal to work with'''
        self.goal_received_time = self.get_clock().now()
        self.get_logger().info(
            f'New goal established: [{msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f}]'
        )
        # Extraction of new goal
        self.goal_x = msg.x
        self.goal_y = msg.y
        self.goal_z = msg.z
        self.goal_received = True
        self.goal_failed = False

        # ID of the current goal
        self.goal_request_id += 1
        if self.current_goal_handle is not None:
            cancel_future = self.current_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda f: self.get_logger().info('Cancelled path request due to being superseded by a new goal')
            )
            self.current_goal_handle = None

        if self.drone_pos is not None:
            self.hold_pos = self.drone_pos.copy()

        # Reset of tracking states and flags
        self.global_path = None
        self.path_requested = False

    def send_path_goal(self):
        '''Sends goal and computation time as a request to the path planner action server'''
        if not self.path_action_client.server_is_ready():
            self.get_logger().warn('Path action server is not ready. Retrying...', throttle_duration_sec=2.0)
            self.path_requested = False
            return

        goal_msg = ComputePath.Goal()
        goal_msg.goal = Point(x=self.goal_x, y=self.goal_y, z=self.goal_z)
        goal_msg.computation_time = self.computation_time
        goal_msg.goal_timestamp = self.goal_received_time.to_msg()

        self.get_logger().info(
            f'Sending path request to path planner action server'
            f'Target goal: [{goal_msg.goal.x}, {goal_msg.goal.y}, {goal_msg.goal.z}]'
            f'Computation time: {goal_msg.computation_time}'
        )

        request_id = self.goal_request_id

        # Sends asynchronously the request to path planner action server
        self.send_goal_future = self.path_action_client.send_goal_async(goal_msg)
        # Callback regarding the acknowledgement of the request by the aciton server
        self.send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, request_id)
        )

    def goal_response_callback(self, future, request_id):
        '''Callback to see the path planner's acknowledgement of the goal request. Useful to determine if goal was accepted by the path planner'''
        if request_id != self.goal_request_id:
            self.get_logger().info('Discarding goal response from a superseded goal request')
            return

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Path planning goal rejected by action server')
            self.path_requested = False
            self.goal_failed = True
            return

        self.current_goal_handle = goal_handle
        self.get_logger().info('Goal accepted. Waiting for path computation...')
        # Waits asynchronously for the planner's response: the geometric path
        self.get_result_future = goal_handle.get_result_async()
        # Callback function after receiving the geometric path
        self.get_result_future.add_done_callback(
            lambda future: self.get_result_callback(future, request_id)
        )

    def get_result_callback(self, future, request_id):
        # Handles the reception of the geometric path and it's convertion in NED frame for the PX4
        if request_id != self.goal_request_id:
            self.get_logger().info('Discarding path result from a superseded goal request')
            return
        self.current_goal_handle = None

        try:
            action_result = future.result().result
        except Exception as e:
            self.get_logger().error(f'Action server crashed or aborted: {e}')
            self.path_requested = False
            return

        if not action_result.success:
            self.get_logger().error(f'Path planning failed: {action_result.message}')
            self.path_requested = False
            self.goal_failed = True
            return

        pts = []
        for p in action_result.path.poses:
            # Makes the conversion of the path from ENU frame to NED frame in PX4
            x_ned = p.pose.position.y
            y_ned = p.pose.position.x
            z_ned = -p.pose.position.z

            pts.append([x_ned, y_ned, z_ned])

        if len(pts) > 0:
            self.global_path = np.array(pts)
            self.first_path_setpoint_logged = False
            self.first_setpoint_timestamp_us = None
            seg_vecs = np.diff(self.global_path, axis=0)
            seg_lens = np.linalg.norm(seg_vecs, axis=1)
            self.path_s = np.concatenate(([0.0], np.cumsum(seg_lens)))
            self.proj_seg_idx = 0
            self.last_s_current = 0.0
            self.hold_pos = None
            elapsed = (self.get_clock().now() - self.goal_received_time).nanoseconds / 1e9
            self.path_ready_pub.publish(Float32(data=elapsed))
            self.get_logger().info(f'{action_result.message} Starting Ruckig tracking ({elapsed:.3f} s since goal)')
        else:
            self.get_logger().warn('Action server returned success but also an empty path')
            self.path_requested = False

    def odom_callback(self, msg: VehicleOdometry):
        '''Updates the node's internal state'''
        self.drone_pos = np.array([msg.position[0], msg.position[1], msg.position[2]])
        self.drone_vel = np.array([msg.velocity[0], msg.velocity[1], msg.velocity[2]])

        q = msg.q
        siny_cosp = 2.0 * (q[0] * q[3] + q[1] * q[2])
        cosy_cosp = 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3])
        self.drone_yaw = float(np.arctan2(siny_cosp, cosy_cosp))

    def px4_echo_callback(self, msg: DebugValue):
        if (self.first_setpoint_timestamp_us is not None
            and msg.ind == 2
            and msg.timestamp >= self.first_setpoint_timestamp_us):
            elapsed = (self.get_clock().now() - self.goal_received_time).nanoseconds / 1e9
            self.first_setpoint_pub.publish(Float32(data=elapsed))
            self.get_logger().info(f'First setpoint confirmed received by PX4 after: {elapsed:.3f} s')
            self.first_setpoint_timestamp_us = None

    def status_callback(self, msg: VehicleStatus):
        '''Reception of the internal safety states of the drone'''
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state
        self.pre_flight_checks_pass = msg.pre_flight_checks_pass
        self.latest_disarming_reason = msg.latest_disarming_reason

    def publish_vehicle_command(self, command, **params):
        '''Helper function for PX4 Vehicle Commands'''
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.target_system = 2
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def publish_offboard_control_heartbeat_signal(self):
        '''Publihses the Offboard Control Mode heartbeat while signaling which setpoints whill be sent'''
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = True
        msg.acceleration = True
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.ocm_pub.publish(msg)

    def reboot(self):
        '''Sends reboot command to flight controller in case it is trapped in a failsafe state'''
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            param1=1.0
        )
        self.get_logger().info("Reboot command sent")
        self.reboot_cmd_sent = True

    def arm(self):
        '''Checks if the vehicle is already armed, if such is the case then  send arm command'''
        if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=1.0
                )
            self.get_logger().info("Sending arm command")
        else:
            self.get_logger().debug('Vehicle is alrady armed. Skipping redundant arm command')

    def engage_offboard_mode(self):
        '''Vehicle Command for setting the PX4 in Offboard Control Mode'''
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0
       )
        self.get_logger().info("Sending command to switch to OffboardControl mode")

    def get_lookahead_target(self):
        '''Created the lookahead target towards which Ruckig must generate a trajectory. Pure Pursuit approach'''
        '''It returns current target position and target velocity'''
        path, path_s = self.global_path, self.path_s
        n_segs = len(path) - 1

        # Window anchored to last known progress -- prevents s_current from
        # jumping backward onto a nearer-but-wrong segment at path self-crossings
        back_margin = 1.0
        fwd_margin = self.lookahead_dist + 2.0
        lo_idx = max(0, np.searchsorted(path_s, max(0.0, self.last_s_current - back_margin)) - 1)
        hi_idx = min(n_segs, np.searchsorted(path_s, self.last_s_current + fwd_margin) + 1)

        best_dist, best_seg, best_proj =  np.inf, self.proj_seg_idx, 0.0
        for seg in range (lo_idx, hi_idx):
            p_a, p_b = path[seg], path[seg + 1]
            v_seg = p_b - p_a
            seg_len = np.linalg.norm(v_seg)
            if seg_len < 1e-6:
                continue
            proj = np.dot(self.drone_pos - p_a, v_seg) /seg_len
            proj_clamped = np.clip(proj, 0.0, seg_len)
            point_on_seg = p_a + (proj_clamped / seg_len) * v_seg
            dist = np.linalg.norm(self.drone_pos - point_on_seg)
            if dist < best_dist:
                best_dist, best_seg, best_proj =  dist, seg, proj_clamped

        s_current = max(path_s[best_seg] + best_proj, self.last_s_current)
        self.last_s_current = s_current
        self.proj_seg_idx = best_seg

        seg_a, seg_b = path[best_seg], path[best_seg + 1]
        seg_len_tangent = max(np.linalg.norm(seg_b - seg_a), 1e-6)
        t_path = (seg_b - seg_a) / seg_len_tangent

        e_along_path = np.dot(self.drone_pos - self.current_cmd_pos, t_path)
        abs_e = abs(e_along_path)

        if e_along_path < 0.0:
            time_stretch = 1.0 - np.clip(abs_e / self.mismatch_pos_thresh, 0.0, 1.0)
        else:
            time_stretch = 1.0

        ramp_t = np.clip((abs_e - self.target_bias_deadband) / self.target_bias_ramp_width, 0.0, 1.0)
        blend = ramp_t * ramp_t * (3.0 - 2.0 * ramp_t)  # smoothstep: 0 at the deadband edge, 1 once fully engaged, zero slope at both ends
        raw_correction = np.clip(self.target_bias_gain * e_along_path, -self.target_bias_max, self.target_bias_max)
        s_correction = raw_correction * blend
        '''
        if abs(e_along_path) > self.target_bias_deadband:
            s_correction = np.clip(self.target_bias_gain * e_along_path, -self.target_bias_max, self.target_bias_max)
        else:
            s_correction = 0.0
        '''

        # First-order estimate of the seed's own arc-length position: the seed
        # sits e_along_path "ahead" of s_current whenever e_along_path < 0.
        # Valid as long as the seed hasn't drifted far cross-track, which the
        # watchdog's pos_err/vel_err already bound.
        s_seed_approx = s_current - e_along_path


        s_base_target = s_current + self.lookahead_dist
        s_min = max(s_current, s_seed_approx)  # never ask Ruckig to go backward past its own seed
        s_target = np.clip(s_base_target + s_correction, s_min, path_s[-1])
        target_idx =  np.clip(np.searchsorted(path_s, s_target), 1, n_segs)
        seg = target_idx - 1
        p_a, p_b = path[seg], path[seg + 1]
        seg_len = path_s[seg + 1] - path_s[seg]
        frac = (s_target - path_s[seg]) / seg_len if seg_len > 1e-6 else 0.0
        target_pos = p_a + frac * (p_b - p_a)

        if s_target < path_s[-1] - 1e-6:
            direction = (p_b - p_a) / max(seg_len, 1e-6)
            target_vel_raw = direction * self.cruise_speed
            ratios = np.abs(target_vel_raw) / np.array(self.max_vel)
            max_ratio = np.max(ratios)
            target_vel = target_vel_raw / max_ratio if max_ratio > 1.0 else target_vel_raw

            remaining_lookahead = s_target - s_current
            distance_to_goal = path_s[-1] - s_current
            vel_scale = np.clip(distance_to_goal / self.braking_dist, 0.0, 1.0)

            nominal_speed = np.linalg.norm(target_vel)
            seed_speed = np.linalg.norm(self.current_cmd_vel)
            min_dir_speed = 0.15  # m/s -- below this, the seed's own heading is too noisy to trust
            if seed_speed > min_dir_speed:
                seed_dir = self.current_cmd_vel / seed_speed
                blended_dir = vel_scale * direction + (1.0 - vel_scale) * seed_dir
                blended_norm = np.linalg.norm(blended_dir)
                blended_dir = blended_dir / blended_norm if blended_norm > 1e-6 else direction
            else:
                blended_dir = direction
            target_vel = blended_dir * (nominal_speed * vel_scale)

            seed_accel = np.linalg.norm(self.current_cmd_acc)
            target_vel_norm = np.linalg.norm(target_vel)
            target_vel_dir = target_vel / target_vel_norm if target_vel_norm > 1e-6 else np.zeros(3)
            setpoint_vel_dir = self.current_cmd_vel / seed_speed if seed_speed > min_dir_speed else np.zeros(3)

            ang_path_tgt = np.degrees(np.arccos(np.clip(np.dot(direction, target_vel_dir), -1.0, 1.0)))
            ang_tgt_setpoint = np.degrees(np.arccos(np.clip(np.dot(target_vel_dir, setpoint_vel_dir), -1.0, 1.0))) if seed_speed > min_dir_speed else 0.0
            
            self.get_logger().info(
                f's_cur={s_current:.2f} s_tgt={s_target:.2f} rem={remaining_lookahead:.2f} '
                f'vel_scale={vel_scale:.2f} seed_speed={seed_speed:.2f} seed_accel={seed_accel:.2f} '
                f'e_along={e_along_path:.2f} best_seg={best_seg} '
                f'target_vel=[{target_vel[0]:.3f},{target_vel[1]:.3f},{target_vel[2]:.3f}] '
                f'tgt_pos=[{target_pos[0]:.2f},{target_pos[1]:.2f},{target_pos[2]:.2f}] '
                f'ang_path_tgt={ang_path_tgt:.1f} ang_tgt_setpoint={ang_tgt_setpoint:.1f}',
                throttle_duration_sec=0.02
            )
            
        else:
            target_vel = np.zeros(3)

        target_vel = target_vel * time_stretch
        return target_pos, target_vel


    def publish_trajectory(self):
        '''Function for publishing the trajectory setpoint to the PX4 quadcopter'''
        # Initialize the setpoint message
        sp = TrajectorySetpoint()
        sp.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        sp.yaw= self.drone_yaw

        # Flag to check if the drone is fully armed and in Offboard Control Mode
        is_engaged = (self.arming_state == VehicleStatus.ARMING_STATE_ARMED) and (self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

        if self.was_engaged and not is_engaged:
            self.get_logger().warn('Dropped out of armed+offboard -- will resync on re-engagement')
            self.is_ruckig_initialized = False
        self.was_engaged = is_engaged

        # Prefligh: stream a hold position setpoint while the node still hasn't received the path and requests it to the path planner
        if self.global_path is None:
            # If not path is available, check if some goal coordinates have been received
            if not self.goal_received:
                # Since no goal has been received yet, proceed to autonomous take off
                if self.takeoff_pos is None:
                    self.takeoff_pos = self.drone_pos.copy()
                    self.takeoff_pos[2] -= self.takeoff_altitude
                    self.get_logger().info(
                        f'Taking off to {self.takeoff_altitude:.1f} m above arming position. '
                        f'Hovering there until a goal is received in topic /drone_1/new_goal'
                    )
                target_pos = self.takeoff_pos
                target_vel = np.zeros(3)
            else:
                # New goal was received, drone must hover while waiting for the path
                if self.hold_pos is None:
                    self.hold_pos = self.drone_pos.copy()
                target_pos = self.hold_pos
                target_vel = np.zeros(3)

                # Now that a goal has been defined, request the path to the path planner if it hasn't been requested already
                if not self.path_requested and not self.goal_failed:
                    self.path_requested = True
                    self.send_path_goal()
        else:
            # If a path is already availabre, get the virtual lookahead target for Ruckig to compute a trajectory towards it
            target_pos, target_vel = self.get_lookahead_target()
            if not self.first_path_setpoint_logged:
                self.first_path_setpoint_logged = True
                self.first_setpoint_timestamp_us = sp.timestamp

        if not self.is_ruckig_initialized:
            self.current_cmd_pos = self.drone_pos.copy()
            self.current_cmd_vel = self.drone_vel.copy()
            self.current_cmd_acc = np.zeros(3)
            self.is_ruckig_initialized = True

        # Loading of the drones's current state and the drone's target state
        self.inp.current_position = self.current_cmd_pos
        self.inp.current_velocity = self.current_cmd_vel
        self.inp.current_acceleration = self.current_cmd_acc
        self.inp.target_position = target_pos
        self.inp.target_velocity = target_vel
        self.inp.target_acceleration = [0.0, 0.0, 0.0]

        # Solve, with a safe fallback if anything goes wrong
        try:
            # Computes optimal motion profile for the exact next self.dt seconds
            res = self.ruckig.update(self.inp, self.out)
            new_dur = self.out.trajectory.duration
            
            #self.get_logger().info(
            #    f'traj_dur={self.out.trajectory.duration:.2f}',
            #    throttle_duration_sec=0.02
            #)


            if self._last_traj_dur is not None and new_dur > 2.5 * self._last_traj_dur and new_dur > 2.0:
                
                self.get_logger().warn(
                    f'Discarding anomalous Ruckig solve: duration jumped from '
                    f'{self._last_traj_dur:.2f}s to {new_dur:.2f}s. Holding last setpoint.'
                )
                
                self._last_traj_dur = new_dur
                sp.position = self.current_cmd_pos.astype(np.float32).tolist()
                sp.velocity = self.current_cmd_vel.astype(np.float32).tolist()
                sp.acceleration = self.current_cmd_acc.astype(np.float32).tolist()
                self.setpoint_pub.publish(sp)
                return

            self._last_traj_dur = new_dur

            if res == Result.Working or res == Result.Finished:
                # Save results in current_cmd variables
                self.current_cmd_pos = np.array(self.out.new_position)
                self.current_cmd_vel = np.array(self.out.new_velocity)
                self.current_cmd_acc = np.array(self.out.new_acceleration)
                self.out.pass_to_input(self.inp)

                # Stores the setpoints to send to the controller
                sp.position = self.current_cmd_pos.astype(np.float32).tolist()
                sp.velocity = self.current_cmd_vel.astype(np.float32).tolist()
                sp.acceleration = self.current_cmd_acc.astype(np.float32).tolist()

                if np.linalg.norm(self.current_cmd_vel[0:2]) > 0.5:
                    sp.yaw = float(np.arctan2(self.current_cmd_vel[1], self.current_cmd_vel[0]))
                else:
                    sp.yaw = self.drone_yaw

                # Setpoint being published to the controller
                self.setpoint_pub.publish(sp)

                # RVIZ trajectory visualization
                # It's published at 10 Hz
                if self.offboard_setpoint_counter % 5 == 0:
                    viz_path = Path()
                    viz_path.header.frame_id = 'world'
                    viz_path.header.stamp = self.get_clock().now().to_msg()

                    duration = self.out.trajectory.duration
                    t_sample = 0.0

                    # Sample the polynomial every 0.1 seconds until the target is reached
                    while t_sample <= duration:
                        p_sample, v_sample, a_sample = self.out.trajectory.at_time(t_sample)
                        pose = PoseStamped()
                        pose.header = viz_path.header
                        # Conversion from NED to ENU for visualization in RVIZ
                        pose.pose.position.x = float(p_sample[1])
                        pose.pose.position.y = float(p_sample[0])
                        pose.pose.position.z = float(-p_sample[2])

                        viz_path.poses.append(pose)
                        t_sample += 0.1

                    self.traj_rviz_pub.publish(viz_path)

            else:
                self.get_logger().warn(f'Ruckig calculation failed with state: {res}')

        except Exception as e:
            self.get_logger().error(f'Ruckig encountered an error: {e}')
            sp.position = self.current_cmd_pos.astype(np.float32).tolist()
            sp.velocity = [0.0, 0.0, 0.0]
            sp.acceleration = [0.0, 0.0, 0.0]
            self.setpoint_pub.publish(sp)

    def control_loop(self):
        '''Main 50 Hz State machine'''
        # If node has not received an odometry message from PX4, mission is aborted
        if self.drone_pos is None:
            return

        if not self.pre_flight_checks_pass:
            self.get_logger().info(
                "STARVING: pre_flight_checks_pass is False. Trapped in return loop.",
                throttle_duration_sec=2.0
            )
            # Initialization or Failsafe Reboot
            if self.latest_disarming_reason == 6 and not self.reboot_cmd_sent:
                self.reboot()
            return

        # Always publish the Offboard Control Mode heartbeat
        self.publish_offboard_control_heartbeat_signal()

        # Pre-flight counter to set the PX4 in Offboard mode. Waits 1 second
        if self.offboard_setpoint_counter == 50:
            self.engage_offboard_mode()
            self.arm()
            self.last_mode_cmd_time = self.get_clock().now()

        # Switch back to offboard & arm the drone again if dropped out
        if self.offboard_setpoint_counter > 75 and self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            now = self.get_clock().now()
            if now - self.last_mode_cmd_time > self.mode_cmd_retry_period:
                self.engage_offboard_mode()
                self.arm()
                self.last_mode_cmd_time = now

        # Trajectory generation and setpoint streaming
        self.publish_trajectory()
        self.offboard_setpoint_counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryGeneratorOffboard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()