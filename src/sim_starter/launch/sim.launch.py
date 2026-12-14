"""Start the MuJoCo simulation and, optionally, the go-to-goal controller.

Examples:
ros2 launch sim_starter sim.launch.py
ros2 launch sim_starter sim.launch.py goal_x:=-2.0 goal_y:=2.4 realtime_factor:=4.0
ros2 launch sim_starter sim.launch.py controller:=false   # drive it yourself
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        'realtime_factor': '1.0',
        'controller': 'true',
        'goal_x': '2.4',
        'goal_y': '0.0',
        'seed': '0',
    }
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    cfg = {k: LaunchConfiguration(k) for k in args}

    sim = Node(
        package='sim_starter', executable='sim_node', name='mujoco_sim', output='screen',
        parameters=[{'realtime_factor': cfg['realtime_factor'], 'seed': cfg['seed']}],
    )
    controller = Node(
        package='sim_starter', executable='go_to_goal', name='go_to_goal', output='screen',
        condition=IfCondition(cfg['controller']),
        parameters=[{'use_sim_time': True, 'goal_x': cfg['goal_x'], 'goal_y': cfg['goal_y']}],
    )
    return LaunchDescription(declared + [sim, controller])
