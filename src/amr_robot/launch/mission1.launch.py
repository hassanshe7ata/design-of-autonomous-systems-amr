"""Mission 1 launch (Task 1: lane following, single 40 cm x 10 m lane).

Starts the simulation (sim_common.py) with the lane world, the camera lane
detector and a lane controller.  Mission 2 has its own mission2.launch.py.
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from sim_common import common_arguments, simulation, tuning_file  # noqa: E402


def generate_launch_description():
    # Hook for the Kalman filter (passes the lane error through for now).
    state_estimator = Node(
        package='amr_robot',
        executable='state_estimator.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('estimator')),
    )
    error_topic = PythonExpression([
        "'/amr/lane_error_filtered' if '", LaunchConfiguration('estimator'),
        "' == 'true' else '/amr/lane_error'",
    ])

    # pid / two_loop are not tuned and always get the default (robust)
    # detector lookahead.
    tuning = tuning_file(PythonExpression([
        "'", LaunchConfiguration('tuning'), "' if '",
        LaunchConfiguration('controller'),
        "' == 'pure_pursuit' else 'robust'",
    ]))

    # --- Perception + control (M2) -------------------------------------
    # Lane detector: camera image -> /amr/lane_error
    lane_detector = Node(
        package='amr_robot',
        executable='lane_detector.py',
        output='screen',
        parameters=[{'use_sim_time': True}, tuning],
    )

    # Which lane controller runs (both gated by enable_pid:=true):
    #   controller:=pid           -> pid_controller.py (default)
    #   controller:=pure_pursuit  -> pure_pursuit_controller.py
    # enable_pid:=false lets manual tests (cmd_vel teleop) run without
    # a lane controller fighting for the same topic.
    use_pid = IfCondition(PythonExpression([
        "'", LaunchConfiguration('enable_pid'), "' == 'true' and '",
        LaunchConfiguration('controller'), "' == 'pid'",
    ]))
    use_pure_pursuit = IfCondition(PythonExpression([
        "'", LaunchConfiguration('enable_pid'), "' == 'true' and '",
        LaunchConfiguration('controller'), "' == 'pure_pursuit'",
    ]))

    two_loop_controller = Node(
        package='amr_robot',
        executable='two_loop_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_pid'), "' == 'true' and '",
            LaunchConfiguration('controller'), "' == 'two_loop'",
        ])),
    )

    pid_controller = Node(
        package='amr_robot',
        executable='pid_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=use_pid,
    )

    pure_pursuit_controller = Node(
        package='amr_robot',
        executable='pure_pursuit_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True, 'error_topic': error_topic},
                    tuning],
        condition=use_pure_pursuit,
    )

    return LaunchDescription([
        *common_arguments(),
        DeclareLaunchArgument('estimator', default_value='false',
                              description='Route the lane error through state_estimator.py'),
        DeclareLaunchArgument('enable_pid', default_value='true',
                              description='Start the lane controller node'),
        DeclareLaunchArgument(
            'controller', default_value='pure_pursuit',
            description='Lane controller: pure_pursuit, two_loop or pid'),
        *simulation('amr_world.sdf'),
        lane_detector,
        state_estimator,
        pid_controller,
        pure_pursuit_controller,
        two_loop_controller,
    ])
