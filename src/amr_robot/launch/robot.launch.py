"""Real robot launch (Raspberry Pi).  No simulation: no Gazebo, no bridge.

    ros2 launch amr_robot robot.launch.py mode:=drive      # keyboard (robot.sh drive)
    ros2 launch amr_robot robot.launch.py mode:=mission1   # lane following
    ros2 launch amr_robot robot.launch.py mode:=mission2   # obstacle avoidance

Device switches, to test one thing at a time:
    motors:=true|false        md02_driver.py (cmd_vel -> wheels, encoders -> odom)
    imu:=true|false           mpu6050_driver.py (/amr/imu)
    camera:=libcamera|v4l2|none   camera_ros or v4l2_camera -> /amr/camera
    ultrasonic:=true|false    hcsr04_driver.py (/amr/range)

Lane detector runs when there is a camera, the Kalman filter when there are
a camera and the IMU (estimator:=false turns it off).  drive starts no
controller; the keyboard runs in robot.sh.  drive also runs the Mission 2
lane manager and the two-lane detector (lane_manager:=false for one lane),
to debug the state machine at walking speed (see lane_manager.py).  In the missions pure pursuit
waits for /amr/go, sent by the console in robot.sh (Enter).  The same nodes and topics as
mission1/mission2.launch.py, with use_sim_time false and the parameters of
config/robot_hw.yaml.
"""

from ament_index_python.packages import (
    PackageNotFoundError, get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os

import yaml

MODES = ('drive', 'mission1', 'mission2')
REAL_TIME = {'use_sim_time': False}


def have(package):
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def cruise_speed(factor, hardware):
    """forward_speed (share of the top speed) -> m/s."""
    if not factor > 0.0:
        raise RuntimeError(f'forward_speed:={factor}: use more than 0, up to 1 (top speed)')
    with open(hardware) as f:
        config = yaml.safe_load(f)
    driver = config['md02_driver']['ros__parameters']
    if factor >= 1.0:
        # everything the motors give: no-load speed, the driver finds the real limit
        return config['/**']['ros__parameters']['max_wheel_speed'] * driver['wheel_radius']
    return factor * driver['top_speed_start']


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    flag = lambda name: arg(name).lower() == 'true'                # noqa: E731
    mode = arg('mode')
    if mode not in MODES:
        raise RuntimeError(f'mode:={mode}: use one of {", ".join(MODES)}')

    share = get_package_share_directory('amr_robot')
    config = os.path.join(share, 'config')
    hardware = os.path.join(config, 'robot_hw.yaml')
    # field: config/camera.yaml (same camera pose and black tape as the sim)
    # home:  config/camera_home.yaml (green tape test at home)
    camera_yaml = os.path.join(config, {'field': 'camera.yaml'}.get(
        arg('camera_config'), f'camera_{arg("camera_config")}.yaml'))
    tuning = os.path.join(config, f'tuning_{arg("tuning")}.yaml')

    def node(executable, *parameters, **kwargs):
        return Node(package='amr_robot', executable=executable, output='screen',
                    parameters=[REAL_TIME, *parameters], **kwargs)

    actions = [LogInfo(msg=f'real robot, mode {mode}')]
    # lookahead:=X overrides config/tuning_*.yaml in all three users of it
    look = {'lookahead': float(arg('lookahead'))} if arg('lookahead') else {}
    if look:
        actions.append(LogInfo(msg=f"lookahead: {look['lookahead']} m"))
    factor = float(arg('forward_speed'))
    speed = cruise_speed(factor, hardware)
    if mode != 'drive':
        actions.append(LogInfo(msg='forward_speed: ' + (
            'top speed' if factor >= 1.0 else f'{factor:g} of top speed = {speed:.2f} m/s')))
    skipped = []

    # --- drivers ---------------------------------------------------------
    if flag('motors'):
        actions.append(node('md02_driver.py', hardware))
    if flag('imu'):
        actions.append(node('mpu6050_driver.py', hardware))
    if flag('ultrasonic'):
        actions.append(node('hcsr04_driver.py', hardware))

    camera = arg('camera')
    width, height = 640, 480                # lane detector and controller assume 640 px
    if camera == 'libcamera' and have('camera_ros'):
        # Pi Camera v1.3 through libcamera; RGB888 is published as bgr8.
        # Sensor in its full-view 1296x972 mode, scaled to 640x480 by the
        # ISP: the 640x480 sensor mode never delivered a frame on our module
        # ("Failed to start streaming: Connection timed out").
        cam_params = {'width': width, 'height': height, 'format': 'RGB888', 'camera': 0}
        fps = float(arg('camera_fps'))
        if fps > 0:
            # fixed frame time: auto exposure may not stretch frames in dim
            # light (15 fps at home), it raises the gain instead
            period = int(1e6 / fps)
            cam_params['FrameDurationLimits'] = [period, period]
        actions.append(Node(
            package='camera_ros', executable='camera_node', name='pi_camera',
            namespace='amr', output='screen',
            parameters=[REAL_TIME, cam_params,
                        {'sensor_mode': arg('camera_sensor_mode')}],
            remappings=[('~/image_raw', '/amr/camera')]))
    elif camera == 'v4l2' and have('v4l2_camera'):
        actions.append(Node(
            package='v4l2_camera', executable='v4l2_camera_node', name='pi_camera',
            namespace='amr', output='screen',
            parameters=[REAL_TIME, {'image_size': [width, height],
                                    'output_encoding': 'rgb8'}],
            remappings=[('image_raw', '/amr/camera')]))
    elif camera != 'none':
        skipped.append(f'camera:={camera} (package not installed or unknown value)')
        camera = 'none'

    # --- perception --------------------------------------------------------
    has_camera = camera != 'none'
    use_filter = has_camera and flag('imu') and flag('estimator')
    # lane manager: always in mission2; in drive too (to watch the state
    # machine while pushing the robot by keyboard), unless lane_manager:=false
    lane_manager = mode == 'mission2' or (
        mode == 'drive' and flag('ultrasonic') and flag('lane_manager'))
    if has_camera:
        actions.append(node('lane_detector.py', tuning, camera_yaml,
                            {'two_lane': lane_manager}, look))
    if use_filter:
        actions.append(node('state_estimator.py', tuning, camera_yaml, hardware, look,
                            {'lane_change': arg('lane_change')}))
    if flag('ultrasonic'):
        actions.append(node('obstacle_detector.py',
                            {'window': int(arg('ultrasonic_window'))}))

    # --- control -------------------------------------------------------------
    if lane_manager:
        actions.append(node('lane_manager.py', {
            'trigger_distance': float(arg('trigger_distance')),
            'change_length': float(arg('change_length'))}))
    if mode in ('mission1', 'mission2'):
        if not has_camera:
            skipped.append('pure pursuit (needs the camera)')
        else:
            error_topic = '/amr/lane_error_filtered' if use_filter else '/amr/lane_error'
            actions.append(node('pure_pursuit_controller.py', tuning, camera_yaml,
                                hardware, {'error_topic': error_topic,
                                           'wait_for_go': flag('wait_for_go'),
                                           'run_log': os.path.join(os.getcwd(), 'log'),
                                           'forward_speed': speed,
                                           'finish_distance': float(arg('finish_distance'))},
                                look))

    # --- supervisor (localhost only: open it through an SSH tunnel) --------
    if flag('supervisor'):
        actions.append(node('supervisor.py'))
        if have('rosbridge_server'):
            actions.append(Node(
                package='rosbridge_server', executable='rosbridge_websocket',
                output='screen',
                parameters=[REAL_TIME, {'port': 9090, 'address': '127.0.0.1'}]))
        else:
            skipped.append('rosbridge (rosbridge_server not installed)')
        actions.append(ExecuteProcess(cmd=[
            'python3', '-m', 'http.server', '8000', '--bind', '127.0.0.1',
            '--directory', os.path.join(share, 'ui')]))

    actions += [LogInfo(msg=f'not started: {s}') for s in skipped]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='drive',
                              description='drive | mission1 | mission2'),
        DeclareLaunchArgument('motors', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('camera', default_value='libcamera',
                              description='libcamera | v4l2 | none'),
        DeclareLaunchArgument('ultrasonic', default_value='true'),
        DeclareLaunchArgument('camera_config', default_value='field',
                              description='field (config/camera.yaml, black tape) '
                                          'or home (config/camera_home.yaml, green tape)'),
        DeclareLaunchArgument('camera_fps', default_value='0',
                              description='libcamera: fixed frame rate (0 = auto '
                                          'exposure decides; dim light -> 15 fps)'),
        DeclareLaunchArgument('camera_sensor_mode', default_value='1296:972',
                              description='libcamera sensor mode "width:height" (OV5647: '
                                          '1296:972 full view; 640:480 failed on our module)'),
        DeclareLaunchArgument('ultrasonic_window', default_value='10',
                              description='obstacle_detector: median of this many readings'),
        DeclareLaunchArgument('lane_manager', default_value='true',
                              description='drive mode: also run the Mission 2 lane '
                                          'manager (two-lane detector) for debugging'),
        DeclareLaunchArgument('estimator', default_value='true',
                              description='Kalman filter (needs camera and IMU)'),
        DeclareLaunchArgument('lane_change', default_value='blind',
                              description='Mission 2 lane change. blind: IMU + encoders '
                                          'only, camera ignored during the change; coast: '
                                          'camera, up to 1.5 s without it; camera: as before'),
        DeclareLaunchArgument('supervisor', default_value='false',
                              description='Supervisor + rosbridge 9090 + page 8000 (localhost); '
                                          'off: it costs CPU the lane detector needs'),
        DeclareLaunchArgument('wait_for_go', default_value='true',
                              description='Missions: hold still until /amr/go (robot.sh console)'),
        DeclareLaunchArgument('lookahead', default_value='0.55',
                              description='Look-ahead distance [m] for lane detector, Kalman '
                                          'filter and pure pursuit (robot runs 2026-12-21: 0.55 '
                                          'wobbles half as much as 0.45 at full speed; empty: '
                                          'tuning yaml, also 0.55)'),
        DeclareLaunchArgument('tuning', default_value='robust',
                              description='config/tuning_<name>.yaml'),
        DeclareLaunchArgument('finish_distance', default_value='10.3',
                              description='full speed for this many m of odometry along the '
                                          'lane, then brake (~0.35 m) and stop for good'),
        DeclareLaunchArgument('forward_speed', default_value='1.0',
                              description='Cruise speed as a share of the top speed: 1 = all '
                                          'the motors give, 0.5 = half (of top_speed_start '
                                          'in robot_hw.yaml)'),
        DeclareLaunchArgument('trigger_distance', default_value='2.3'),
        DeclareLaunchArgument('change_length', default_value='1.6'),
        OpaqueFunction(function=setup),
    ])
