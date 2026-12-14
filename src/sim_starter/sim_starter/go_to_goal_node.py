"""Go-to-goal controller with lidar-based obstacle avoidance.

A deliberately small "gap following" controller: among the lidar headings
that are clear of obstacles, steer toward the one closest to the goal.
It is meant to be read, modified and replaced, not to compete with Nav2.

Subscribes:  /odom, /scan
Publishes:   /cmd_vel, /goal_reached (latched Bool)
"""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def choose_heading(
    ranges: np.ndarray,
    angles: np.ndarray,
    goal_bearing: float,
    goal_distance: float,
    clearance: float,
    half_width: float,
    previous: float | None = None,
    stickiness: float = 0.6,
) -> float | None:
    """Pick the free lidar heading closest to the goal bearing.

    A heading is free if every beam whose ray passes within ``half_width``
    of that heading's centreline is farther than ``clearance`` (or farther
    than the goal itself). Returns None if no heading is free.

    ``previous`` is last cycle's choice (robot frame). Penalising changes to
    it stops the classic dither of flipping left/right around an obstacle.
    """
    # No return means open space: use a large finite range so inf * 0 cannot make NaN.
    finite = np.where(np.isfinite(ranges), ranges, 1e6)
    need = min(clearance, goal_distance)
    best, best_cost = None, math.inf
    for heading in angles:
        diff = angles - heading
        rel = np.abs(np.arctan2(np.sin(diff), np.cos(diff)))
        # Beams near this heading whose lateral offset is inside the robot corridor.
        near = rel < math.pi / 2
        lateral = finite[near] * np.sin(rel[near])
        forward = finite[near] * np.cos(rel[near])
        in_corridor = lateral < half_width
        if np.any(forward[in_corridor] < need):
            continue
        cost = abs(wrap_angle(heading - goal_bearing))
        if previous is not None:
            cost += stickiness * abs(wrap_angle(heading - previous))
        if cost < best_cost:
            best, best_cost = float(heading), cost
    return best


class GoToGoal(Node):

    def __init__(self) -> None:
        super().__init__('go_to_goal')
        p = self.declare_parameter
        self.goal = (float(p('goal_x', 2.4).value), float(p('goal_y', 0.0).value))
        self.tolerance = float(p('tolerance', 0.15).value)
        self.max_linear = float(p('max_linear', 0.5).value)
        self.max_angular = float(p('max_angular', 1.5).value)
        self.clearance = float(p('clearance', 0.6).value)
        self.half_width = float(p('robot_half_width', 0.28).value)
        self.k_angular = float(p('k_angular', 2.0).value)
        self.stickiness = float(p('stickiness', 0.6).value)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.done_pub = self.create_publisher(Bool, 'goal_reached', latched)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, 10)
        self.create_timer(0.05, self._control)

        self.pose = None
        self.scan = None
        self._prev_world_heading = None
        self.reached = False
        self.done_pub.publish(Bool(data=False))
        self.get_logger().info(f'Driving to goal ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _on_scan(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        self.scan = (ranges, angles)

    def _control(self) -> None:
        if self.pose is None or self.scan is None:
            return
        cmd = Twist()
        x, y, yaw = self.pose
        dx, dy = self.goal[0] - x, self.goal[1] - y
        distance = math.hypot(dx, dy)

        if self.reached or distance < self.tolerance:
            if not self.reached:
                self.reached = True
                self.get_logger().info(f'Goal reached at ({x:.2f}, {y:.2f})')
                self.done_pub.publish(Bool(data=True))
            self.cmd_pub.publish(cmd)  # zero twist: hold position
            return

        bearing = wrap_angle(math.atan2(dy, dx) - yaw)
        ranges, angles = self.scan
        previous = None
        if self._prev_world_heading is not None:
            previous = wrap_angle(self._prev_world_heading - yaw)
        heading = choose_heading(ranges, angles, bearing, distance,
                                 self.clearance, self.half_width, previous,
                                 self.stickiness)
        self._prev_world_heading = None if heading is None else heading + yaw
        if heading is None:
            cmd.angular.z = self.max_angular * 0.5  # boxed in: rotate to search
        else:
            cmd.angular.z = float(np.clip(self.k_angular * heading,
                                          -self.max_angular, self.max_angular))
            # Slow down while turning hard and when close to the goal.
            cmd.linear.x = self.max_linear * max(0.0, math.cos(heading)) ** 2 \
                * min(1.0, distance / 0.5)
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GoToGoal()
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
