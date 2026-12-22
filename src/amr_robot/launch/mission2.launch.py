"""Mission 2 launch (Task 2: obstacle avoidance with lane switching).

Two-lane road (40 cm lanes, 10 m), obstacle 1 in the right lane and
obstacle 2 in the left lane.  The robot starts in the right lane.

Nodes: lane_detector (two-lane mode), ultrasonic_sim, obstacle_detector,
lane_manager, state_estimator, pure_pursuit_controller, on top of sim_common.py.
The obstacle positions only place boxes in the world; the robot finds them
with its ultrasonic sensor.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from sim_common import (common_arguments, error_topic, estimator_argument, simulation,
                        supervisor_actions, supervisor_argument, tuning_file,
                        camera_file)  # noqa: E402

START_LINE_X = -5.0              # where the road begins
OBSTACLE_SIZE = (0.15, 0.20, 0.20)  # m: length, width, height
LANE_Y = {1: 0.0, 2: 0.45}       # obstacle 1 right lane, obstacle 2 left lane


def spawn_obstacles(context):
    """Boxes whose front faces are obstacleN_distance from the start line."""
    if LaunchConfiguration('obstacles').perform(context) != 'true':
        return []
    color = LaunchConfiguration('obstacle_color').perform(context)
    size = ' '.join(map(str, OBSTACLE_SIZE))
    nodes = []
    for n, y in LANE_Y.items():
        distance = float(LaunchConfiguration(f'obstacle{n}_distance').perform(context))
        x = START_LINE_X + distance + OBSTACLE_SIZE[0] / 2.0
        sdf = (
            f"<sdf version='1.9'><model name='obstacle{n}'><static>true</static>"
            f"<link name='box'>"
            f"<collision name='c'><geometry><box><size>{size}</size></box></geometry></collision>"
            f"<visual name='v'><geometry><box><size>{size}</size></box></geometry>"
            f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>"
            f"</visual></link></model></sdf>")
        nodes.append(Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-string', sdf, '-name', f'obstacle{n}',
                       '-x', str(x), '-y', str(y), '-z', str(OBSTACLE_SIZE[2] / 2.0)]))
    return nodes


def number(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def generate_launch_description():
    tuning = tuning_file(LaunchConfiguration('tuning'))
    camera = camera_file()
    sim = {'use_sim_time': True}

    def node(executable, *parameters, **kwargs):
        return Node(package='amr_robot', executable=executable, output='screen',
                    parameters=[sim, *parameters], **kwargs)

    return LaunchDescription([
        *common_arguments(),
        DeclareLaunchArgument('obstacles', default_value='true',
                              description='Place the two boxes'),
        DeclareLaunchArgument('obstacle1_distance', default_value='4.0',
                              description='Right lane box, from the start line [m]'),
        DeclareLaunchArgument('obstacle2_distance', default_value='8.0',
                              description='Left lane box, from the start line [m]'),
        DeclareLaunchArgument('obstacle_color', default_value='0.6 0.45 0.25',
                              description='Box colour "r g b" (default cardboard)'),
        DeclareLaunchArgument('trigger_distance', default_value='2.3',
                              description='Change lane when an obstacle is this close [m]'),
        DeclareLaunchArgument('change_length', default_value='1.6',
                              description='Longest travel used for a lane change [m] '
                                          '(shorter after a late trigger)'),
        DeclareLaunchArgument('ultrasonic_model', default_value='field',
                              description='field: real HC-SR04 on the granite '
                                          '(+-20 deg cone, floor and stray echoes); '
                                          'ideal: narrow and clean'),
        DeclareLaunchArgument('ultrasonic_window', default_value='10',
                              description='obstacle_detector median window (readings)'),
        DeclareLaunchArgument('cmd_delay', default_value='0.0',
                              description='Delay of every pure pursuit command [s]: '
                                          'mimics the real robot overshooting in turns'),
        DeclareLaunchArgument('lane_change', default_value='blind',
                              description='blind: lane change on IMU + encoders, camera '
                                          'ignored; coast: camera, 1.5 s without it '
                                          'allowed; camera: as before'),
        DeclareLaunchArgument('blind_above', default_value='0.0',
                              description='Test: camera finds no lane while turned more '
                                          'than this [deg] to the tapes (real camera: '
                                          '30-45); 0 = off'),
        estimator_argument(),
        supervisor_argument(),
        DeclareLaunchArgument('enable_control', default_value='true',
                              description='Start pure pursuit'),
        *simulation('two_lane_world.sdf', extra_bridges=[
            '/amr/scan_raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']),
        OpaqueFunction(function=spawn_obstacles),
        *supervisor_actions(),
        node('lane_detector.py', tuning, camera, {'two_lane': True,
                                                  'blind_above': number('blind_above')}),
        node('ultrasonic_sim.py', {'model': LaunchConfiguration('ultrasonic_model')}),
        node('obstacle_detector.py', {'window': ParameterValue(
            LaunchConfiguration('ultrasonic_window'), value_type=int)}),
        node('lane_manager.py', {
            'trigger_distance': number('trigger_distance'),
            'change_length': number('change_length'),
        }),
        node('state_estimator.py', tuning, camera,
             {'lane_change': LaunchConfiguration('lane_change')},
             condition=IfCondition(LaunchConfiguration('estimator'))),
        node('pure_pursuit_controller.py', tuning, camera,
             {'error_topic': error_topic(), 'output_delay': number('cmd_delay')},
             condition=IfCondition(LaunchConfiguration('enable_control'))),
    ])
