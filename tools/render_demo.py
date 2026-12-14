"""Render a top-down animation of the robot driving to a goal.

Uses the ROS-free sim core and the same controller logic as the ROS node,
so it runs anywhere MuJoCo + matplotlib are installed (no GPU, no display).

    python3 tools/render_demo.py out.gif [goal_x goal_y]
"""

import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation, patches  # noqa: E402
import numpy as np  # noqa: E402

from sim_starter.go_to_goal_node import choose_heading, wrap_angle  # noqa: E402
from sim_starter.sim_core import DiffDriveSim  # noqa: E402

try:
    from ament_index_python.packages import get_package_share_directory
    MODEL = os.path.join(get_package_share_directory('sim_starter'), 'models',
                         'diff_drive_world.xml')
except Exception:  # running from a source checkout
    MODEL = os.path.join(os.path.dirname(__file__), '..', 'src', 'sim_starter', 'models',
                         'diff_drive_world.xml')


def simulate(goal, dt=0.05, limit=40.0):
    sim = DiffDriveSim(MODEL, seed=0)
    angles = sim.scan_config.angles()
    frames, prev = [], None
    while sim.time < limit:
        p = sim.pose()
        ranges = sim.scan()
        frames.append((p.x, p.y, p.yaw, ranges.copy()))
        dx, dy = goal[0] - p.x, goal[1] - p.y
        dist = math.hypot(dx, dy)
        if dist < 0.15:
            break
        bearing = wrap_angle(math.atan2(dy, dx) - p.yaw)
        prev_rel = None if prev is None else wrap_angle(prev - p.yaw)
        h = choose_heading(ranges, angles, bearing, dist, 0.6, 0.28, prev_rel, 0.6)
        prev = None if h is None else h + p.yaw
        if h is None:
            sim.set_cmd_vel(0.0, 0.75)
        else:
            sim.set_cmd_vel(0.5 * max(0.0, math.cos(h)) ** 2 * min(1.0, dist / 0.5),
                            float(np.clip(2.0 * h, -1.5, 1.5)))
        sim.step(int(round(dt / sim.timestep)))
    for _ in range(15):  # hold on the final frame
        frames.append(frames[-1])
    return sim, angles, frames


def world_boxes(sim):
    import mujoco
    m = sim.model
    boxes = []
    for g in range(m.ngeom):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and m.geom_group[g] == 0:
            (x, y, _), (sx, sy, _) = m.geom_pos[g], m.geom_size[g]
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ''
            boxes.append((x - sx, y - sy, 2 * sx, 2 * sy, name.startswith('obstacle')))
    return boxes


def render(out_path, goal):
    sim, angles, frames = simulate(goal)
    fig, ax = plt.subplots(figsize=(5, 5), dpi=100)
    fig.subplots_adjust(0, 0, 1, 1)
    ax.set_xlim(-3.2, 3.2)
    ax.set_ylim(-3.2, 3.2)
    ax.set_aspect('equal')
    ax.axis('off')
    for x, y, w, h, is_obstacle in world_boxes(sim):
        ax.add_patch(patches.Rectangle((x, y), w, h,
                                       color='#d9733a' if is_obstacle else '#8c939c'))
    ax.plot(*goal, marker='*', markersize=18, color='#2a9d55')
    path, = ax.plot([], [], color='#3b6fd9', lw=2)
    rays = ax.scatter([], [], s=3, color='#d94a4a')
    body = patches.Rectangle((-0.15, -0.12), 0.3, 0.24, color='#1f4fb8')
    ax.add_patch(body)
    label = ax.text(-2.9, 2.85, '', fontsize=10, family='monospace', va='top')
    xs, ys = [], []

    def update(i):
        x, y, yaw, ranges = frames[i]
        xs.append(x)
        ys.append(y)
        path.set_data(xs[:i + 1], ys[:i + 1])
        hit = np.isfinite(ranges)
        a = angles[hit] + yaw
        rays.set_offsets(np.c_[x + ranges[hit] * np.cos(a), y + ranges[hit] * np.sin(a)])
        t = matplotlib.transforms.Affine2D().rotate(yaw).translate(x, y) + ax.transData
        body.set_transform(t)
        label.set_text(f't = {min(i, len(frames) - 16) * 0.05:4.1f} s  ROS 2 + MuJoCo')
        return path, rays, body, label

    anim = animation.FuncAnimation(fig, update, frames=len(frames), blit=False)
    anim.save(out_path, writer=animation.PillowWriter(fps=20))
    print(f'wrote {out_path} ({len(frames)} frames)')


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'demo.gif'
    goal = (float(sys.argv[2]), float(sys.argv[3])) if len(sys.argv) > 3 else (2.4, 0.0)
    render(out, goal)
