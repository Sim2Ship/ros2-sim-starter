# ROS 2 Sim Starter, by Sim2Ship

**A working ROS 2 robot simulation with automated tests, in one `make test`.**
ROS 2 Jazzy + MuJoCo, fully headless: no GPU and no display needed, and CI-ready out of the box.

![Robot avoiding an obstacle on its way to the goal](media/demo.gif)

[![sim-tests](https://github.com/Sim2Ship/ros2-sim-starter/actions/workflows/ci.yml/badge.svg)](https://github.com/Sim2Ship/ros2-sim-starter/actions/workflows/ci.yml)

Most robotics teams lose their first weeks to plumbing: simulator installs,
clock sync, TF frames, and a CI setup that can't run a simulator. This kit
gives you all of it already wired together and tested, so you can start on
the part that's actually your robot.

## What's inside

| Piece | What it does |
|---|---|
| `sim_node` | MuJoCo physics wrapped as a ROS 2 node. Publishes `/clock`, `/odom`, `/scan`, `/joint_states`, `/collision` and TF; takes `/cmd_vel`. Runs faster than real time for CI. |
| `go_to_goal` | A small, readable lidar-based controller that drives to a goal and avoids obstacles. Replace it with your own stack. |
| `sim_core.py` | The physics layer, with no ROS dependency, so you can unit-test it with plain pytest in milliseconds. |
| Tests | Unit tests for the physics, lint, and an **end-to-end simulation test**: launch the real nodes and fail the build if the robot collides or misses its goal. |
| CI | A GitHub Actions workflow that runs every test on every push. |
| `render_demo.py` | Renders a top-down GIF of a run, for docs, PRs and demos. |

## Quick start

You only need Docker and `make`.

```bash
git clone https://github.com/Sim2Ship/ros2-sim-starter.git && cd ros2-sim-starter
make test                          # build the image and run all tests (~1 min after the first build)
make sim                           # watch the robot drive to the default goal
make sim GOAL_X=-2.0 GOAL_Y=2.4    # pick a different goal
make shell                         # a shell with the workspace sourced
make demo-gif                      # render media/out/demo.gif
```

In a second terminal (`docker exec -it <container> bash`) you can use all the usual tools:
`ros2 topic echo /odom`, `ros2 topic hz /scan`, `ros2 run tf2_tools view_frames`.

## Topics and frames

| Topic | Type | Notes |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Robot stops if no command arrives for 0.5 s |
| `/odom` | `nav_msgs/Odometry` | Ground-truth pose, `odom` → `base_link` |
| `/scan` | `sensor_msgs/LaserScan` | 180 rays, 360°, 8 m, 1 cm Gaussian noise |
| `/joint_states` | `sensor_msgs/JointState` | Left and right wheel |
| `/collision` | `std_msgs/Bool` (latched) | Becomes `true` on first contact with anything but the floor |
| `/clock` | `rosgraph_msgs/Clock` | Sim time; run other nodes with `use_sim_time:=true` |

TF tree: `odom → base_link → lidar_link`.

## Make it yours

- **Change the world:** edit `src/sim_starter/models/diff_drive_world.xml`. Any box in geom group 0 becomes an obstacle the lidar can see.
- **Swap the controller:** stop launching `go_to_goal` (`controller:=false`) and publish `/cmd_vel` from your own node.
- **Add a scenario test:** copy `test/test_drive_to_goal_launch.py` and change the goal or the world. Each test is a pass/fail statement about robot behavior.
- **Speed up CI:** raise `REALTIME_FACTOR` in the test. The default world runs well above 3× on a standard GitHub runner.

## Why MuJoCo?

It installs from PyPI in seconds, runs headless on any CPU, is deterministic for a given seed, and is what much of the robot-learning community already uses. That makes it ideal for CI. If you also use Gazebo or Isaac Sim, the ROS interface here (`/cmd_vel`, `/odom`, `/scan`, TF) is the same, so your controllers and tests carry over.

## Pro version (launching soon)

Sim2Ship Pro adds a work-cell arm with joint trajectory control, a warehouse world with path planning, domain randomization, and scenario regression suites that run hundreds of randomized simulations and produce an HTML report ([see a sample](https://sim2ship.github.io/ros2-sim-starter/sample-report/report.html)). Nav2, Gazebo and multi-robot support are next. [Join the Pro waitlist](https://github.com/Sim2Ship/ros2-sim-starter/issues/new?template=pro-waitlist.yml) for early-bird pricing, or visit [sim2ship.github.io/ros2-sim-starter](https://sim2ship.github.io/ros2-sim-starter/).

Built by **Sim2Ship**: simulate it, test it, ship it.

## License

Apache-2.0. Use it in commercial projects. See [LICENSE](LICENSE).
