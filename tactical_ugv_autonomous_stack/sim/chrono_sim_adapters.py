#!/usr/bin/env python3
"""Adapters between the Chrono demo_ROS_artcar_depth simulation and the tactical UGV stack.

Simulation-only: nothing here is used on the real vehicle, and none of the stack's own nodes are
modified. Started by bridge_nodes.launch.py when `chrono_sim:=true`. Message types differ between
the two sides, so topic remapping alone cannot connect them:

  Chrono -> stack   /odom/pose  (PoseStamped)  + /odom/twist (TwistStamped)
                    =>  /odom (nav_msgs/Odometry), consumed by zed_odom_to_legacy_pose
  stack  -> Chrono  /drive (ackermann_msgs/AckermannDriveStamped, from control_sequence_to_ackermann)
                    =>  /input/driver_inputs (chrono_ros_interfaces/DriverInputs)

Conventions handled here:
  * ChROSBodyHandler publishes the pose in the world frame but stamps header.frame_id with the BODY
    name, and its linear twist is the WORLD-frame velocity (GetPosDt) while the angular twist is in
    the body frame. nav_msgs/Odometry (and zed_odom_to_legacy_pose, which rotates body -> world)
    expects the linear twist in child_frame_id, so the linear velocity is rotated into the body
    frame here.
  * AckermannDrive.speed [m/s] and steering_angle [rad, + = left] become DriverInputs:
      steering = steering_angle / max_steer_rad, clamped to [-1, 1]   (ARTcar max steer = 25 deg)
      throttle/braking from a PI speed controller on the measured forward speed.
  * Chrono's driver holds whatever the last message set, and the demo starts with the brakes on, so
    this node publishes braking=1 until a fresh /drive command arrives and again if commands go
    stale (the stack's own safe-stop sends speed=0, which also brakes).
"""

import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from ackermann_msgs.msg import AckermannDriveStamped
from chrono_ros_interfaces.msg import DriverInputs
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from tactical_ugv_autonomous_stack.msg import LegacyPose


def rotate_by_conjugate(q, v):
    """Rotate world-frame vector v into the body frame of quaternion q (v_body = R(q)^T v)."""
    x, y, z, w = -q.x, -q.y, -q.z, q.w  # conjugate
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


class ChronoSimAdapters(Node):
    def __init__(self):
        super().__init__('chrono_sim_adapters')

        self.declare_parameter('chrono_pose_topic', '/odom/pose')
        self.declare_parameter('chrono_twist_topic', '/odom/twist')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'artcar_chassis')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('driver_inputs_topic', '/input/driver_inputs')
        # Chrono's nominal 25 deg max steering (0.436 rad). Measured on run 04-18-32 (R2 0.90,
        # 0.1 s lag): with a 0.79x scaling the car yawed at 1.24x the request, i.e. 0.98x at plain
        # 25 deg. (An earlier 0.79 estimate from a noisier fit was wrong.)
        self.declare_parameter('max_steer_rad', 25.0 * math.pi / 180.0)
        self.declare_parameter('speed_kp', 1.0)       # throttle per m/s of speed error
        self.declare_parameter('speed_ki', 1.0)       # throttle per m/s*s of integrated error
        # Throttle floor while a speed is commanded: the ARTcar (rolling resistance + stiction) does
        # not move at throttle ~0.1, which is what the PI loop commands for the MPC's first step
        # (~0.1 m/s from rest), so the car sat still and the integrator crawled.
        # Only applied while nearly stopped (measured speed < breakaway_speed): applying it while
        # rolling kept the car driving on the tiny speeds the MPC commands as it slows into the goal.
        self.declare_parameter('min_throttle', 0.25)
        self.declare_parameter('breakaway_speed', 0.05)
        # /odom publish rate. The legacy planner reads pose from a TCP stream at ~31 Hz
        # (communication_parameters.txt pose_freq=25 -> 1e6/(25+6) us) and never drops samples, so
        # anything faster (Chrono publishes at 50 Hz) builds a backlog and the planner sees a pose
        # that lags further behind every second (its X0 stayed at the start pose for 17 s).
        self.declare_parameter('odom_rate_hz', 20.0)
        self.declare_parameter('throttle_ff', 0.0)    # throttle per m/s of commanded speed
        self.declare_parameter('brake_kp', 1.0)       # braking per m/s of overspeed
        self.declare_parameter('brake_deadband', 0.05)  # m/s of overspeed tolerated before braking
        self.declare_parameter('stop_speed', 0.08)    # commanded speed below this => hold brakes
        self.declare_parameter('command_timeout_sec', 0.5)
        self.declare_parameter('publish_rate_hz', 50.0)
        # Stop at the goal. Once within the MPC's goal tolerance (System_params.txt, 0.3 m) the MPC
        # often cannot solve any more (speed-bound violations) and the last plan keeps replaying,
        # so the car kept driving/steering at the goal (run 04-18-32: cmd 0.65 m/s at the goal).
        # /ugv/pose and /ugv/goal share the planner's grid frame, so they can be compared directly.
        self.declare_parameter('goal_stop_radius', 0.3)

        p = lambda n: self.get_parameter(n).value
        self.odom_frame = p('odom_frame_id')
        self.child_frame = p('child_frame_id')
        self.max_steer = p('max_steer_rad')
        self.kp, self.ki, self.ff = p('speed_kp'), p('speed_ki'), p('throttle_ff')
        self.brake_kp, self.brake_db = p('brake_kp'), p('brake_deadband')
        self.stop_speed = p('stop_speed')
        self.timeout = p('command_timeout_sec')
        self.min_throttle = p('min_throttle')
        self.breakaway_speed = p('breakaway_speed')
        self.odom_period = 1.0 / p('odom_rate_hz')
        self.last_odom_stamp = None

        self.last_twist = None
        self.speed = 0.0          # measured forward speed [m/s]
        self.cmd_speed = 0.0
        self.cmd_steer_rad = 0.0
        self.cmd_time = None      # node-clock time of the last /drive message
        self.integral = 0.0
        self.prev_t = None

        # Per-run CSV of what was commanded vs what the car did, next to the planner's diagnostic
        # logs (launch sets UGV_LOG_DIR). Columns: sim time, /drive speed + steering_angle, the
        # DriverInputs sent, and the measured forward speed / yaw rate / heading from Chrono.
        log_dir = os.environ.get('UGV_LOG_DIR', '.')
        self.csv = open(os.path.join(log_dir, 'chrono_sim_adapters_log.csv'), 'w', buffering=1)
        self.csv.write('t,cmd_speed,cmd_steer_rad,steering,throttle,braking,speed,yaw_rate,psi,x,y\n')
        self.yaw_rate = 0.0
        self.psi = 0.0
        self.pos = (0.0, 0.0)

        self.odom_pub = self.create_publisher(Odometry, p('odom_topic'), 10)
        self.inputs_pub = self.create_publisher(DriverInputs, p('driver_inputs_topic'), 10)
        self.create_subscription(TwistStamped, p('chrono_twist_topic'), self.on_twist, 10)
        self.create_subscription(PoseStamped, p('chrono_pose_topic'), self.on_pose, 10)
        self.create_subscription(AckermannDriveStamped, p('drive_topic'), self.on_drive,
                                 QoSProfile(depth=1))
        self.goal = None
        self.grid_pos = None
        self.stop_radius = p('goal_stop_radius')
        self.create_subscription(PointStamped, '/ugv/goal', self.on_goal, 10)
        self.create_subscription(LegacyPose, '/ugv/pose', self.on_grid_pose, 10)
        self.create_timer(1.0 / p('publish_rate_hz'), self.on_timer)

        self.get_logger().info(
            f"{p('chrono_pose_topic')} + {p('chrono_twist_topic')} -> {p('odom_topic')} "
            f"({self.odom_frame} -> {self.child_frame}); {p('drive_topic')} -> "
            f"{p('driver_inputs_topic')} (max_steer={math.degrees(self.max_steer):.1f} deg)")

    # --- Chrono -> stack -------------------------------------------------------------------
    def on_twist(self, msg):
        self.last_twist = msg

    def on_pose(self, msg):
        if self.last_twist is None:
            return  # need a velocity to build a complete Odometry message
        q = msg.pose.orientation
        lin = self.last_twist.twist.linear
        v_body = rotate_by_conjugate(q, (lin.x, lin.y, lin.z))
        self.speed = v_body[0]
        self.yaw_rate = self.last_twist.twist.angular.z  # body frame; ~world yaw rate on flat ground
        self.psi = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pos = (msg.pose.position.x, msg.pose.position.y)

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom_stamp is not None and stamp - self.last_odom_stamp < self.odom_period - 1e-6:
            return  # rate-limit /odom (the speed estimate above is still updated every message)
        self.last_odom_stamp = stamp

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.child_frame
        out.pose.pose = msg.pose
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = v_body
        out.twist.twist.angular = self.last_twist.twist.angular  # already body frame
        self.odom_pub.publish(out)

    def on_goal(self, msg):
        self.goal = (msg.point.x, msg.point.y)

    def on_grid_pose(self, msg):
        self.grid_pos = (msg.x, msg.y)

    def at_goal(self):
        if self.goal is None or self.grid_pos is None:
            return False
        return math.hypot(self.goal[0] - self.grid_pos[0], self.goal[1] - self.grid_pos[1]) < self.stop_radius

    # --- stack -> Chrono -------------------------------------------------------------------
    def on_drive(self, msg):
        self.cmd_speed = float(msg.drive.speed)
        self.cmd_steer_rad = float(msg.drive.steering_angle)
        self.cmd_time = self.get_clock().now()

    def on_timer(self):
        now = self.get_clock().now()
        dt = 0.0 if self.prev_t is None else (now - self.prev_t).nanoseconds * 1e-9
        self.prev_t = now

        out = DriverInputs()
        fresh = self.cmd_time is not None and (now - self.cmd_time).nanoseconds * 1e-9 < self.timeout
        if not fresh or self.cmd_speed < self.stop_speed or self.at_goal():
            self.integral = 0.0
            out.steering = 0.0 if (not fresh or self.at_goal()) else self.steer_norm()
            out.throttle = 0.0
            out.braking = 1.0
        else:
            err = self.cmd_speed - self.speed
            self.integral = max(-1.0, min(1.0, self.integral + err * dt))
            throttle = self.ff * self.cmd_speed + self.kp * err + self.ki * self.integral
            out.steering = self.steer_norm()
            floor = self.min_throttle if self.speed < self.breakaway_speed else 0.0
            out.throttle = max(floor, min(1.0, throttle))
            over = self.speed - self.cmd_speed - self.brake_db
            out.braking = max(0.0, min(1.0, self.brake_kp * over)) if over > 0.0 else 0.0
            if out.braking > 0.0:
                out.throttle = 0.0
        self.inputs_pub.publish(out)
        self.csv.write(f"{now.nanoseconds * 1e-9:.3f},{self.cmd_speed:.3f},{self.cmd_steer_rad:.4f},"
                       f"{out.steering:.4f},{out.throttle:.3f},{out.braking:.3f},{self.speed:.3f},"
                       f"{self.yaw_rate:.4f},{self.psi:.4f},{self.pos[0]:.3f},{self.pos[1]:.3f}\n")

    def steer_norm(self):
        return max(-1.0, min(1.0, self.cmd_steer_rad / self.max_steer))


def main():
    rclpy.init(args=sys.argv)
    node = ChronoSimAdapters()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
