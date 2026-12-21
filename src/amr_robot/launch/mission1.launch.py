"""Mission 1 launch (Task 1: lane following, single 40 cm x 10 m lane).

Starts the simulation (sim_common.py) with the lane world, the camera lane
detector and a lane controller.  Mission 2 has its own mission2.launch.py.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from sim_common import (common_arguments, error_topic, estimator_argument, simulation,
                        supervisor_actions, supervisor_argument, tuning_file,
                        camera_file)  # noqa: E402


def generate_launch_description():
    tuning = tuning_file(LaunchConfiguration('tuning'))
    camera = camera_file()

    # Kalman filter: camera + IMU + encoders -> /amr/lane_error_filtered.
    state_estimator = Node(
        package='amr_robot',
        executable='state_estimator.py',
        output='screen',
        parameters=[{'use_sim_time': True}, tuning, camera],
        condition=IfCondition(LaunchConfiguration('estimator')),
    )

    # --- Perception + control (M2) -------------------------------------
    # Lane detector: camera image -> /amr/lane_error
    lane_detector = Node(
        package='amr_robot',
        executable='lane_detector.py',
        output='screen',
        parameters=[{'use_sim_time': True}, tuning, camera],
    )

    # enable_pid:=false lets manual tests (cmd_vel teleop) run without
    # the lane controller fighting for the same topic.
    use_pure_pursuit = IfCondition(LaunchConfiguration('enable_pid'))

    pure_pursuit_controller = Node(
        package='amr_robot',
        executable='pure_pursuit_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True, 'error_topic': error_topic()},
                    tuning, camera],
        condition=use_pure_pursuit,
    )

    return LaunchDescription([
        *common_arguments(),
        estimator_argument(),
        supervisor_argument(),
        DeclareLaunchArgument('world', default_value='amr_world.sdf',
                              description='amr_world.sdf (one lane) or '
                                          'two_lane_world.sdf (the field: three tapes)'),
        DeclareLaunchArgument('enable_pid', default_value='true',
                              description='Start the lane controller node'),
        *simulation(LaunchConfiguration('world')),
        lane_detector,
        *supervisor_actions(),
        state_estimator,
        pure_pursuit_controller,
    ])
