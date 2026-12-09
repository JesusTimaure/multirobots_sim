#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
from px4_msgs.msg import (TrajectorySetpoint, OffboardControlMode,
                           VehicleCommand, VehicleStatus, VehicleOdometry)

TAKEOFF_ALT = 3.0     # m above ground
HOVER_SETTLE_S = 5.0  # s to hold at altitude before stepping
STEP_VALUE = 1.0      # m/s
STEP_HOLD_S = 3.0     # s of vx=0 before the step, once hovering

class StepCommander(Node):
    def __init__(self):
        super().__init__('velocity_step_commander')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          history=HistoryPolicy.KEEP_LAST, depth=1)
        self.ocm_pub = self.create_publisher(OffboardControlMode, '/px4_1/fmu/in/offboard_control_mode', qos)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, '/px4_1/fmu/in/trajectory_setpoint', qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/px4_1/fmu/in/vehicle_command', qos)
        self.odom_sub = self.create_subscription(VehicleOdometry, '/px4_1/fmu/out/vehicle_odometry', self.odom_cb, qos)
        self.status_sub = self.create_subscription(VehicleStatus, '/px4_1/fmu/out/vehicle_status_v1', self.status_cb, qos)

        self.drone_pos = None
        self.takeoff_pos = None
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.counter = 0
        self.hover_reached_at = None
        self.step_fired_at = None

        self.timer = self.create_timer(0.02, self.tick)  # 50 Hz

    def odom_cb(self, msg):
        self.drone_pos = np.array([msg.position[0], msg.position[1], msg.position[2]])

    def status_cb(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def publish_vehicle_command(self, command, **params):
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

    def tick(self):
        if self.drone_pos is None:
            return

        if self.takeoff_pos is None:
            self.takeoff_pos = self.drone_pos.copy()
            self.takeoff_pos[2] -= TAKEOFF_ALT

        now_ns = self.get_clock().now().nanoseconds

        ocm = OffboardControlMode()
        is_engaged = (self.arming_state == VehicleStatus.ARMING_STATE_ARMED
                      and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        hovering = is_engaged and np.linalg.norm(self.drone_pos - self.takeoff_pos) < 0.3

        if hovering and self.hover_reached_at is None:
            self.hover_reached_at = now_ns
            self.get_logger().info('Hover reached, settling before step test.')

        sp = TrajectorySetpoint()
        sp.timestamp = int(now_ns / 1000)

        if not hovering:
            # Position control: climb to / hold at takeoff altitude
            ocm.position = True
            ocm.velocity = False
            sp.position = self.takeoff_pos.astype(float).tolist()
            sp.velocity = [float('nan')] * 3
        else:
            elapsed_hover = (now_ns - self.hover_reached_at) / 1e9
            ocm.position = False
            ocm.velocity = True
            sp.position = [float('nan')] * 3
            if elapsed_hover < HOVER_SETTLE_S:
                sp.velocity = [0.0, 0.0, 0.0]
            else:
                elapsed_since_settle = elapsed_hover - HOVER_SETTLE_S
                vx = STEP_VALUE if elapsed_since_settle >= STEP_HOLD_S else 0.0
                if vx != 0.0 and self.step_fired_at is None:
                    self.step_fired_at = now_ns
                    self.get_logger().info(f'STEP FIRED at t={now_ns}')
                sp.velocity = [vx, 0.0, 0.0]

        ocm.timestamp = int(now_ns / 1000)
        self.ocm_pub.publish(ocm)
        self.sp_pub.publish(sp)

        # Arm + engage offboard after ~1s of streaming, exactly like traj_gen_offboard_nodeV3 does
        self.counter += 1
        if self.counter == 50:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

def main():
    rclpy.init()
    rclpy.spin(StepCommander())

if __name__ == '__main__':
    main()

