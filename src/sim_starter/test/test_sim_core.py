"""Fast physics-level tests: no ROS graph needed."""

import math
import os

import numpy as np
import pytest

from sim_starter.go_to_goal_node import choose_heading, wrap_angle
from sim_starter.sim_core import DiffDriveSim

MODEL = os.path.join(os.path.dirname(__file__), '..', 'models', 'diff_drive_world.xml')


@pytest.fixture
def sim():
    return DiffDriveSim(MODEL, seed=0)


def seconds(sim, s):
    sim.step(int(round(s / sim.timestep)))


def test_spawns_at_origin_without_collision(sim):
    pose = sim.pose()
    assert abs(pose.x) < 1e-6 and abs(pose.y) < 1e-6
    assert not sim.in_collision()


def test_drives_straight(sim):
    sim.set_cmd_vel(0.5, 0.0)
    seconds(sim, 1.0)
    pose = sim.pose()
    assert 0.4 < pose.x < 0.55, pose
    assert abs(pose.y) < 0.02 and abs(pose.yaw) < 0.02
    lin, _ = sim.body_twist()
    assert lin[0] == pytest.approx(0.5, abs=0.03)


def test_turns_in_place(sim):
    sim.set_cmd_vel(0.0, 1.0)
    seconds(sim, 2.0)
    pose = sim.pose()
    assert math.hypot(pose.x, pose.y) < 0.05
    _, ang = sim.body_twist()
    assert ang[2] == pytest.approx(1.0, abs=0.05)


def test_lidar_sees_obstacle_ahead(sim):
    ranges = sim.scan()
    front = ranges[len(ranges) // 2]  # angle 0 is the middle ray
    # Obstacle face is at x = 1.1 m; lidar noise is 1 cm.
    assert front == pytest.approx(1.1, abs=0.05)
    assert np.all(ranges[np.isfinite(ranges)] > 0.1)


def test_detects_collision(sim):
    sim.set_cmd_vel(0.5, 0.0)
    for _ in range(100):
        seconds(sim, 0.1)
        if sim.in_collision():
            break
    assert sim.in_collision()
    assert sim.pose().x < 1.1


def test_choose_heading_prefers_goal_when_clear():
    angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
    ranges = np.full(180, np.inf)
    heading = choose_heading(ranges, angles, 0.3, 5.0, 0.6, 0.28)
    assert heading == pytest.approx(0.3, abs=math.radians(2.1))


def test_choose_heading_avoids_blocked_bearing():
    angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
    ranges = np.full(180, np.inf)
    ranges[np.abs(angles) < 0.3] = 0.4  # wall straight ahead
    heading = choose_heading(ranges, angles, 0.0, 5.0, 0.6, 0.28)
    assert heading is not None and abs(wrap_angle(heading)) > 0.3
