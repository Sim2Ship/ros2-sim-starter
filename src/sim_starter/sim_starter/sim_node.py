"""ROS 2 wrapper around the MuJoCo simulation.

Publishes:   /clock, /odom, /scan, /joint_states, /collision, TF (odom -> base_link)
Subscribes:  /cmd_vel (geometry_msgs/Twist)

This node is the clock source: other nodes should run with use_sim_time:=true.
"""

import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from sim_starter.sim_core import DiffDriveSim, ScanConfig
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def _stamp(sim_time: float) -> Time:
    sec = int(math.floor(sim_time))
    return Time(sec=sec, nanosec=int((sim_time - sec) * 1e9))


class SimNode(Node):

    def __init__(self) -> None:
        super().__init__('mujoco_sim')
        default_model = os.path.join(
            get_package_share_directory('sim_starter'), 'models', 'diff_drive_world.xml')
        p = self.declare_parameter
        model_path = p('model_path', default_model).value
        self.realtime_factor = float(p('realtime_factor', 1.0).value)
        publish_rate = float(p('publish_rate', 50.0).value)
        scan_rate = float(p('scan_rate', 10.0).value)
        self.cmd_timeout = float(p('cmd_timeout', 0.5).value)
        scan_cfg = ScanConfig(
            num_rays=int(p('scan_rays', 180).value),
            range_max=float(p('scan_range_max', 8.0).value),
            noise_std=float(p('scan_noise_std', 0.01).value),
        )
        self.sim = DiffDriveSim(
            model_path,
            wheel_radius=float(p('wheel_radius', 0.05).value),
            wheel_separation=float(p('wheel_separation', 0.30).value),
            scan=scan_cfg,
            seed=int(p('seed', 0).value),
        )

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.collision_pub = self.create_publisher(Bool, 'collision', latched)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.tf_pub = TransformBroadcaster(self)
        self._publish_static_tf()

        self._last_cmd_time = -math.inf
        self._collided = False
        self._tick_period = 1.0 / publish_rate
        self._scan_period = 1.0 / scan_rate
        self._next_scan = 0.0
        self._wall_start = time.monotonic()
        self.collision_pub.publish(Bool(data=False))
        self.create_timer(self._tick_period, self._tick)
        self.get_logger().info(
            f'MuJoCo sim running: model={model_path} realtime_factor={self.realtime_factor}')

    # ---------------------------------------------------------------- input
    def _on_cmd_vel(self, msg: Twist) -> None:
        self.sim.set_cmd_vel(msg.linear.x, msg.angular.z)
        self._last_cmd_time = self.sim.time

    # ----------------------------------------------------------------- loop
    def _tick(self) -> None:
        # Keep sim time locked to wall time * realtime_factor.
        target = (time.monotonic() - self._wall_start) * self.realtime_factor
        steps = int((target - self.sim.time) / self.sim.timestep)
        if steps <= 0:
            return
        self.sim.step(steps)

        if self.sim.time - self._last_cmd_time > self.cmd_timeout:
            self.sim.set_cmd_vel(0.0, 0.0)  # safety stop on stale commands

        now = _stamp(self.sim.time)
        self.clock_pub.publish(Clock(clock=now))
        self._publish_odom(now)
        self._publish_joints(now)
        if self.sim.time >= self._next_scan:
            self._publish_scan(now)
            self._next_scan = self.sim.time + self._scan_period

        if self.sim.in_collision() and not self._collided:
            self._collided = True
            pose = self.sim.pose()
            self.get_logger().warn(
                f'Collision at t={self.sim.time:.2f}s pose=({pose.x:.2f}, {pose.y:.2f})')
            self.collision_pub.publish(Bool(data=True))

    # ------------------------------------------------------------ publishers
    def _publish_static_tf(self) -> None:
        t = TransformStamped()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'lidar_link'
        t.transform.translation.z = 0.09
        t.transform.rotation.w = 1.0
        self._static_tf = StaticTransformBroadcaster(self)
        self._static_tf.sendTransform(t)

    def _publish_odom(self, now: Time) -> None:
        pos, quat = self.sim.pose3d()
        lin, ang = self.sim.body_twist()
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = (
            float(v) for v in pos)
        o = odom.pose.pose.orientation
        o.w, o.x, o.y, o.z = (float(v) for v in quat)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = float(lin[0]), float(lin[1])
        odom.twist.twist.angular.z = float(ang[2])
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = odom.pose.pose.position.x
        tf.transform.translation.y = odom.pose.pose.position.y
        tf.transform.translation.z = odom.pose.pose.position.z
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf_pub.sendTransform(tf)

    def _publish_joints(self, now: Time) -> None:
        pos, vel = self.sim.wheel_states()
        js = JointState()
        js.header.stamp = now
        js.name = list(self.sim.wheel_joints)
        js.position, js.velocity = pos, vel
        self.joint_pub.publish(js)

    def _publish_scan(self, now: Time) -> None:
        cfg = self.sim.scan_config
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = cfg.angle_min
        scan.angle_max = cfg.angle_min + cfg.angle_increment * (cfg.num_rays - 1)
        scan.angle_increment = cfg.angle_increment
        scan.scan_time = self._scan_period
        scan.range_min = cfg.range_min
        scan.range_max = cfg.range_max
        scan.ranges = [float(r) for r in self.sim.scan()]
        self.scan_pub.publish(scan)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimNode()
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
