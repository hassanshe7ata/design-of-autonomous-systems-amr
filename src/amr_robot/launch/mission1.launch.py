"""Mission 1 launch (Task 1: Lane Following).

Dedicated to mission 1 only: single-lane world (amr_world.sdf) with the
camera lane detector + PID. A separate mission2 launch file will be
added once the Task 2 code (two-lane world, obstacles, lane switching)
exists.

Launches Gazebo Sim (headless by default; gui:=true opens the GUI
window), the robot state publisher, spawns the robot into the sim, and
loads the ros2_control controllers.

Important (ROS 2 Jazzy / gz_ros2_control architecture):
  The controller_manager runs INSIDE Gazebo Sim -- it is created by the
  GazeboSimROS2ControlPlugin that is embedded in the URDF. Therefore this
  launch file must NOT start an external ros2_control_node; the spawners
  simply connect to /amr/controller_manager once the model is spawned.
"""

import os
import re
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def mecanum_sdf(urdf_path):
    """Convert the URDF to SDF with the roller friction fixed in the chassis.

    A wheel's fdir1 (roller direction) must not rotate with the wheel.  SDF
    expresses that with gz:expressed_in, which the URDF converter drops.
    """
    sdf = subprocess.run(['gz', 'sdf', '-p', urdf_path], check=True,
                         capture_output=True, text=True).stdout
    sdf = sdf[sdf.index('<sdf'):]
    sdf = sdf.replace('<sdf ', "<sdf xmlns:gz='http://gazebosim.org/schema' ", 1)
    sdf, count = re.subn(r'<fdir1>', "<fdir1 gz:expressed_in='chassis'>", sdf)
    if count != 4:
        raise RuntimeError(f'expected 4 wheel fdir1 entries, found {count}')
    with tempfile.NamedTemporaryFile(
            'w', prefix='amr_robot_', suffix='.sdf', delete=False) as f:
        f.write(sdf)
    return f.name


def generate_launch_description():
    pkg_amr_robot = get_package_share_directory('amr_robot')

    # Make the lane world findable by Gazebo (prepends our worlds dir to
    # GZ_SIM_RESOURCE_PATH, keeping anything already set).
    worlds_dir = os.path.join(pkg_amr_robot, 'worlds')
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[worlds_dir, ':', os.path.dirname(pkg_amr_robot), ':', EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')],
    )

    # The VSCode snap terminal exports GTK_PATH / GSETTINGS_SCHEMA_DIR /
    # etc. pointing into /snap/...; gz-gui then loads snap GTK modules
    # whose RPATH pulls in snap core20's libpthread -> symbol lookup
    # crash. Point them at the system copies instead (harmless when
    # running headless).
    snap_env_fixes = [
        SetEnvironmentVariable(name='GTK_PATH', value='/usr/lib/x86_64-linux-gnu/gtk-3.0'),
        SetEnvironmentVariable(name='GTK_EXE_PREFIX', value='/usr'),
        SetEnvironmentVariable(name='GTK_IM_MODULE', value=''),
        SetEnvironmentVariable(name='GIO_MODULE_DIR', value='/usr/lib/x86_64-linux-gnu/gio/modules'),
        SetEnvironmentVariable(name='GSETTINGS_SCHEMA_DIR', value='/usr/share/glib-2.0/schemas'),
        SetEnvironmentVariable(name='LOCPATH', value='/usr/lib/locale'),
    ]

    # Gazebo Sim. Headless default: "-s" = server only (no GUI window);
    # "--headless-rendering" lets the camera sensor render without a
    # display. gui:=true drops "-s" so the gz GUI window opens (the
    # env fixes above stop the snap libpthread crash).
    gz_args_common = '-r -v 1 --headless-rendering amr_world.sdf'
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])]),
        launch_arguments=[('gz_args', ['-s ', gz_args_common])],
        condition=UnlessCondition(LaunchConfiguration('gui')),
    )
    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])]),
        launch_arguments=[('gz_args', [gz_args_common])],
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    urdf_path = os.path.join(pkg_amr_robot, 'urdf', 'amr_robot.urdf')

    # Publishes the robot description (latched) and TF for fixed joints.
    # Namespaced "amr" so it matches the controller manager namespace
    # (robot_description and joint_states both live under /amr/...).
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='amr',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': open(urdf_path, 'r').read(),
        }],
    )

    # One-shot: spawns the robot (SDF made from the URDF) as "amr_robot".
    # Exits as soon as the entity is created -> used to sequence the
    # controller spawners below.  Initial pose comes from launch args so
    # tests can start offset from the lane center.
    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        namespace='amr',
        output='screen',
        arguments=[
            '-file', mecanum_sdf(urdf_path),
            '-name', 'amr_robot',
            '-x', LaunchConfiguration('start_x'),
            '-y', LaunchConfiguration('start_y'),
            '-z', LaunchConfiguration('start_z'),
            '-Y', LaunchConfiguration('start_yaw'),
        ],
    )

    # Loads the joint state broadcaster into the (in-Gazebo) controller
    # manager. Runs only after the entity has been spawned.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/amr/controller_manager'],
    )

    # Loads the differential-drive controller (parameters come both from
    # the URDF <parameters> block and from this --param-file, same as the
    # official gz_ros2_control demo). Runs after the joint state
    # broadcaster has been spawned successfully.
    diff_drive_base_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_base_controller',
            '--param-file',
            PathJoinSubstitution([FindPackageShare('amr_robot'), 'config', 'amr_diff_drive.yaml']),
            '-c', '/amr/controller_manager',
        ],
    )

    # Bridges: simulation clock + camera image (gz -> ROS).
    # Robot velocity / odometry flow through ros2_control (diff_drive
    # controller), not through gz topics.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/amr/camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/amr/imu_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/amr/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        output='screen',
    )

    # Sequence: spawn entity -> joint_state_broadcaster -> diff drive.
    # (Same OnProcessExit chaining as gz_ros2_control_demos.)
    spawn_then_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )
    jsb_then_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_base_controller_spawner],
        )
    )

    # Cheap-IMU model: /amr/imu_raw (ideal) -> /amr/imu (noisy, drifting).
    imu_noise = Node(
        package='amr_robot',
        executable='imu_noise.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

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

    # Tuning profile (config/tuning_<name>.yaml), shared by the lane
    # detector and pure pursuit.  pid / two_loop are not tuned and always
    # get the default (robust) detector lookahead.
    tuning_file = PathJoinSubstitution([
        FindPackageShare('amr_robot'), 'config',
        PythonExpression([
            "'tuning_' + ('", LaunchConfiguration('tuning'), "' if '",
            LaunchConfiguration('controller'),
            "' == 'pure_pursuit' else 'robust') + '.yaml'",
        ]),
    ])

    # --- Perception + control (M2) -------------------------------------
    # Lane detector: camera image -> /amr/lane_error
    lane_detector = Node(
        package='amr_robot',
        executable='lane_detector.py',
        output='screen',
        parameters=[{'use_sim_time': True}, tuning_file],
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
                    tuning_file],
        condition=use_pure_pursuit,
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open the Gazebo GUI window'),
        DeclareLaunchArgument('tuning', default_value='robust',
                              description='Pure pursuit tuning profile in config/tuning_<name>.yaml'),
        DeclareLaunchArgument('estimator', default_value='false',
                              description='Route the lane error through state_estimator.py'),
        DeclareLaunchArgument('enable_pid', default_value='true',
                              description='Start the lane controller node'),
        DeclareLaunchArgument(
            'controller', default_value='pure_pursuit',
            description='Lane controller: pure_pursuit, two_loop or pid'),
        DeclareLaunchArgument('start_x', default_value='-4.8',
                              description='Initial robot x [m]'),
        DeclareLaunchArgument('start_y', default_value='0.0',
                              description='Initial robot y [m]'),
        DeclareLaunchArgument('start_z', default_value='0.01',
                              description='Initial robot z [m] (drop-in)'),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='Initial robot yaw [rad]'),
        gz_resource_path,
        *snap_env_fixes,
        gz_sim_headless,
        gz_sim_gui,
        robot_state_publisher,
        # Event handlers must be registered before their target actions run.
        spawn_then_jsb,
        jsb_then_diff_drive,
        gz_spawn_entity,
        bridge,
        lane_detector,
        imu_noise,
        state_estimator,
        pid_controller,
        pure_pursuit_controller,
        two_loop_controller,
    ])
