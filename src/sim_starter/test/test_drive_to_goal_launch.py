"""Simulation integration test: the robot must reach its goal without collisions.

Runs the real ROS 2 nodes, the same way you would on a robot, faster than
real time. This is the test your CI runs on every push.
"""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

REALTIME_FACTOR = 3.0
TIMEOUT_WALL_S = 60.0


@pytest.mark.launch_test
def generate_test_description():
    sim = launch_ros.actions.Node(
        package='sim_starter', executable='sim_node', name='mujoco_sim',
        parameters=[{'realtime_factor': REALTIME_FACTOR}])
    controller = launch_ros.actions.Node(
        package='sim_starter', executable='go_to_goal', name='go_to_goal',
        parameters=[{'use_sim_time': True, 'goal_x': 2.4, 'goal_y': 0.0}])
    return launch.LaunchDescription([
        sim, controller, launch_testing.actions.ReadyToTest(),
    ]), {'sim': sim, 'controller': controller}


class TestDriveToGoal(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('drive_to_goal_test')

    def tearDown(self):
        self.node.destroy_node()

    def test_reaches_goal_without_collision(self):
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state = {'reached': False, 'collided': False}
        self.node.create_subscription(
            Bool, 'goal_reached', lambda m: state.update(reached=state['reached'] or m.data),
            latched)
        self.node.create_subscription(
            Bool, 'collision', lambda m: state.update(collided=state['collided'] or m.data),
            latched)

        deadline = time.monotonic() + TIMEOUT_WALL_S
        while time.monotonic() < deadline and not state['reached'] and not state['collided']:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertFalse(state['collided'], 'Robot collided with an obstacle')
        self.assertTrue(state['reached'], f'Goal not reached within {TIMEOUT_WALL_S}s')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
