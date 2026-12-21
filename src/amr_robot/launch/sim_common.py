"""Everything both missions share: Gazebo, robot, controllers, sensors.

Used by mission1.launch.py and mission2.launch.py (not launched on its own).

Important (ROS 2 Jazzy / gz_ros2_control architecture):
  The controller_manager runs INSIDE Gazebo Sim -- it is created by the
  GazeboSimROS2ControlPlugin that is embedded in the URDF. Therefore no
  external ros2_control_node is started; the spawners simply connect to
  /amr/controller_manager once the model is spawned.
"""

import os
import re
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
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


def common_arguments():
    return [
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open the Gazebo GUI window'),
        DeclareLaunchArgument('tuning', default_value='robust',
                              description='Pure pursuit tuning profile in config/tuning_<name>.yaml'),
        DeclareLaunchArgument('start_x', default_value='-5.22',
                              description='Initial robot x [m]: front wheels 3 cm behind the start line x = -5.0'),
        DeclareLaunchArgument('start_y', default_value='0.0',
                              description='Initial robot y [m]'),
        DeclareLaunchArgument('start_z', default_value='0.01',
                              description='Initial robot z [m] (drop-in)'),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='Initial robot yaw [rad]'),
        DeclareLaunchArgument('follow', default_value='true',
                              description='With gui:=true, the GUI camera follows the robot'),
        DeclareLaunchArgument('follow_offset', default_value='-0.2 0 0.4',
                              description='Follow camera offset from the robot "x y z" [m] '
                                          '(x < 0 = behind, z = up)'),
    ]


# Waits for the Gazebo GUI, then makes its camera follow the robot at a fixed
# offset (the GUI's own Follow button uses a far offset and resets the zoom).
FOLLOW_SCRIPT = '''
read X Y Z <<< "$0"
ready=0
for i in $(seq 60); do
  gz service -l 2>/dev/null | grep -q '^/gui/follow$' && { ready=1; break; }
  sleep 1
done
[ $ready = 1 ] || { echo "follow camera: Gazebo GUI not found"; exit 0; }
# The services set target and offset, the topic also the gain.  Sent several
# times: a single "gz topic -p" message is often lost (the GUI
# has not discovered the publisher yet) or arrives before the robot is in the
# GUI scene; repeating it is harmless.
for i in $(seq 10); do
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \\
    --timeout 1000 --req 'data: "amr_robot"' >/dev/null 2>&1
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d \\
    --reptype gz.msgs.Boolean --timeout 1000 --req "x: $X, y: $Y, z: $Z" >/dev/null 2>&1
  gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, \\
follow_target: {name: 'amr_robot'}, follow_offset: {x: $X, y: $Y, z: $Z}, \\
follow_pgain: 0.3"
  sleep 1
done
echo "follow camera: amr_robot, offset $X $Y $Z"
'''


def follow_camera():
    """GUI camera follows the robot (gui:=true follow:=true)."""
    return ExecuteProcess(
        cmd=['bash', '-c', FOLLOW_SCRIPT, LaunchConfiguration('follow_offset')],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('gui'), "' == 'true' and '",
            LaunchConfiguration('follow'), "' == 'true'"])),
    )


def supervisor_argument():
    return DeclareLaunchArgument(
        'supervisor', default_value='true',
        description='Supervisor + rosbridge (port 9090) + UI page (http://localhost:8000)')


def supervisor_actions():
    """Supervisor node, rosbridge websocket and the static UI page.

    Everything listens on localhost only.
    """
    condition = IfCondition(LaunchConfiguration('supervisor'))
    ui_dir = os.path.join(get_package_share_directory('amr_robot'), 'ui')
    return [
        Node(package='amr_robot', executable='supervisor.py', output='screen',
             parameters=[{'use_sim_time': True}], condition=condition),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             output='screen',
             parameters=[{'port': 9090, 'address': '127.0.0.1',
                          'use_sim_time': True}],
             condition=condition),
        ExecuteProcess(
            cmd=['python3', '-m', 'http.server', '8000',
                 '--bind', '127.0.0.1', '--directory', ui_dir],
            condition=condition),
    ]


def estimator_argument():
    return DeclareLaunchArgument(
        'estimator', default_value='true',
        description='Kalman filter (camera + IMU + encoders)')


def error_topic():
    """Lane error pure pursuit follows: filtered, or the raw camera error."""
    return PythonExpression([
        "'/amr/lane_error_filtered' if '", LaunchConfiguration('estimator'),
        "' == 'true' else '/amr/lane_error'",
    ])


def simulation(world, extra_bridges=()):
    """Actions that start `world` with the robot, controllers and sensors."""
    pkg_amr_robot = get_package_share_directory('amr_robot')
    urdf_path = os.path.join(pkg_amr_robot, 'urdf', 'amr_robot.urdf')

    # Make the worlds and meshes findable by Gazebo (prepended to
    # GZ_SIM_RESOURCE_PATH, keeping anything already set).
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(pkg_amr_robot, 'worlds'), ':',
               os.path.dirname(pkg_amr_robot), ':',
               EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')],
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
    # display. gui:=true drops "-s" so the gz GUI window opens.
    # world: a file name, or a launch substitution (mission1 world:=...)
    gz_args_common = ['-r -v 1 --headless-rendering ', world]
    gz_launch = PythonLaunchDescriptionSource(
        [PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])])
    gz_sim_headless = IncludeLaunchDescription(
        gz_launch, launch_arguments=[('gz_args', ['-s ', *gz_args_common])],
        condition=UnlessCondition(LaunchConfiguration('gui')))
    gz_sim_gui = IncludeLaunchDescription(
        gz_launch, launch_arguments=[('gz_args', gz_args_common)],
        condition=IfCondition(LaunchConfiguration('gui')))

    # Publishes the robot description (latched) and TF for fixed joints.
    # Namespaced "amr" so it matches the controller manager namespace.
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

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/amr/controller_manager'],
    )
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

    # Bridges: clock and sensors (gz -> ROS).  Velocity commands and wheel
    # odometry flow through ros2_control, not through gz topics.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/amr/camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/amr/imu_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/amr/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            *extra_bridges,
        ],
        output='screen',
    )

    # Cheap-IMU model: /amr/imu_raw (ideal) -> /amr/imu (noisy, drifting).
    imu_noise = Node(
        package='amr_robot',
        executable='imu_noise.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Sequence: spawn entity -> joint_state_broadcaster -> diff drive.
    # Event handlers must be registered before their target actions run.
    spawn_then_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[joint_state_broadcaster_spawner]))
    jsb_then_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_base_controller_spawner]))

    return [
        gz_resource_path,
        follow_camera(),
        *snap_env_fixes,
        gz_sim_headless,
        gz_sim_gui,
        robot_state_publisher,
        spawn_then_jsb,
        jsb_then_diff_drive,
        gz_spawn_entity,
        bridge,
        imu_noise,
    ]


def camera_file():
    """config/camera.yaml: camera pose and field of view."""
    return PathJoinSubstitution([FindPackageShare('amr_robot'), 'config', 'camera.yaml'])


def tuning_file(name_substitution):
    """config/tuning_<name>.yaml, shared by lane detector and pure pursuit."""
    return PathJoinSubstitution([
        FindPackageShare('amr_robot'), 'config',
        ['tuning_', name_substitution, '.yaml'],
    ])
