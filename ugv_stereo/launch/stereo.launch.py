"""Start the whole stereo pipeline with one command.

  ros2 launch launch/stereo.launch.py                       # RealSense D435i (default)
  ros2 launch launch/stereo.launch.py low_power:=true       # 6 Hz depth, no colour (battery)
  ros2 launch launch/stereo.launch.py camera_z:=0.45 camera_pitch_deg:=20
  ros2 launch launch/stereo.launch.py camera:=webcams outdoor:=true   # the two C920s
  ros2 launch launch/stereo.launch.py replay:=true          # process a webcam recording (see README)

Starts, with camera:=realsense (default):
  - the realsense2_camera driver with config/realsense.yaml (or realsense_low_power.yaml);
    depth is computed on the camera; its point cloud is published as /points2.
    Needs ~/realsense_ws sourced (see README).
With camera:=webcams:
  - stereo_capture.py with config/capture_indoor.yaml or capture_outdoor.yaml
  - stereo_depth.py (rectification, disparity, point cloud; multithreaded SGBM)
    with config/stereo_depth.yaml; or, with matcher:=stereo_image_proc,
    stereo_image_proc with config/disparity_params.yaml loaded once it's running
Always:
  - the camera position on the robot (TF: base_link -> camera_link; for the webcams also
    camera_link -> stereo_left_optical, the RealSense driver publishes its own optical frames)
  - remote_view.py: small topics for viewing over Wi-Fi          (remote_view:=false to skip)
  - foxglove_bridge on port 8765, if installed                   (foxglove:=false to skip)

With replay:=true (webcam recordings only), the cameras and camera position aren't
started; instead bag_decompress.py turns the recorded JPEG images back into raw images,
and the camera position comes from the recording. Play the recording with
`ros2 bag play <folder>` in another terminal.

Run it from the ugv_stereo folder, or give the full path to this file.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
SCRIPTS = os.path.join(ROOT, 'scripts')
CONFIG = os.path.join(ROOT, 'config')


def generate_launch_description():
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('camera', default_value='realsense',
                              description='realsense (Intel D435i) or webcams (the two C920s)'),
        DeclareLaunchArgument('realsense_params', default_value='',
                              description='settings file for the RealSense driver; empty = config/realsense.yaml, '
                                          'or config/realsense_low_power.yaml with low_power:=true'),
        DeclareLaunchArgument('outdoor', default_value='false',
                              description='webcams: use config/capture_outdoor.yaml (automatic exposure)'),
        DeclareLaunchArgument('matcher', default_value='stereo_depth',
                              description='stereo_depth (multithreaded, ~14 Hz) or stereo_image_proc (~4 Hz)'),
        DeclareLaunchArgument('depth_params', default_value=os.path.join(CONFIG, 'stereo_depth.yaml'),
                              description='settings for stereo_depth.py'),
        DeclareLaunchArgument('disparity_params', default_value=os.path.join(CONFIG, 'disparity_params.yaml'),
                              description='settings for stereo_image_proc'),
        DeclareLaunchArgument('camera_x', default_value='0.20', description='m, left lens ahead of the robot centre'),
        DeclareLaunchArgument('camera_y', default_value='0.05', description='m, left lens to the left of the centre line'),
        DeclareLaunchArgument('camera_z', default_value='0.30', description='m, left lens above the ground'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='0.0', description='degrees tilted down'),
        DeclareLaunchArgument('remote_view', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('replay', default_value='false',
                              description='process a recording instead of the live cameras'),
        DeclareLaunchArgument('low_power', default_value='false',
                              description='cut current draw: RealSense depth at 6 Hz without colour; webcams '
                                          '~5 Hz depth on the low-power A55 cores only'),
    ]
    low_power = PythonExpression(["'", arg('low_power'), "'.lower() == 'true'"])
    replaying = PythonExpression(["'", arg('replay'), "'.lower() == 'true'"])
    # a replay is always of a webcam recording
    realsense = PythonExpression(["'", arg('camera'), "' == 'realsense' and not ", replaying])
    webcams = PythonExpression(["not ", realsense])
    live, replay = UnlessCondition(arg('replay')), IfCondition(arg('replay'))
    live_webcams = IfCondition(PythonExpression(["not ", replaying, " and not ", realsense]))

    # ---- RealSense D435i: depth computed on the camera
    rs_params = PythonExpression([
        "'", arg('realsense_params'), "' or ('", os.path.join(CONFIG, 'realsense_low_power.yaml'),
        "' if ", low_power, " else '", os.path.join(CONFIG, 'realsense.yaml'), "')"])
    rs = Node(package='realsense2_camera', executable='realsense2_camera_node', namespace='camera', name='camera',
              parameters=[rs_params], output='screen', emulate_tty=True,
              remappings=[('/camera/camera/depth/color/points', '/points2')],
              condition=IfCondition(realsense))

    # ---- the two C920 webcams: synchronized capture and stereo matching on the Pi

    capture_params = PythonExpression([
        "'", os.path.join(CONFIG, 'capture_outdoor.yaml'), "' if '", arg('outdoor'),
        "'.lower() == 'true' else '", os.path.join(CONFIG, 'capture_indoor.yaml'), "'"])
    capture = ExecuteProcess(
        # low_power: publish every 3rd pair (~5 Hz), so everything downstream does a third of the work
        cmd=['python3', os.path.join(SCRIPTS, 'stereo_capture.py'), '--ros-args', '--params-file', capture_params,
             '-p', ['publish_every:=', PythonExpression(["'3' if ", low_power, " else '1'"])]],
        name='stereo_capture', output='screen', condition=live_webcams)
    decompress = ExecuteProcess(cmd=['python3', os.path.join(SCRIPTS, 'bag_decompress.py')],
                                name='bag_decompress', output='screen', condition=replay)

    is_sip = PythonExpression(["'", arg('matcher'), "' == 'stereo_image_proc'"])
    use_sip = IfCondition(PythonExpression([webcams, ' and ', is_sip]))

    depth_cmd = ['python3', os.path.join(SCRIPTS, 'stereo_depth.py'), '--ros-args', '--params-file', arg('depth_params')]
    depth = ExecuteProcess(cmd=depth_cmd, name='stereo_depth', output='screen',
                           condition=IfCondition(PythonExpression([webcams, ' and not ', is_sip, ' and not ', low_power])))
    # low_power: run the matcher on the four A55 cores (cpu0-3) only. They use far less
    # power than the A76 cores (cpu4-7), which can then stay idle at their lowest clock.
    depth_low = ExecuteProcess(cmd=['taskset', '-c', '0-3'] + depth_cmd + ['-p', 'threads:=4'],
                               name='stereo_depth', output='screen',
                               condition=IfCondition(PythonExpression([webcams, ' and not ', is_sip, ' and ', low_power])))

    stereo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('stereo_image_proc'), 'launch', 'stereo_image_proc.launch.py')),
        launch_arguments={'left_namespace': '/stereo_sync/left', 'right_namespace': '/stereo_sync/right',
                          'approximate_sync': 'True'}.items(), condition=use_sip)

    # The disparity node only exists once stereo_image_proc has started, so retry
    # loading the tuned settings for up to 30 s.
    load_params = TimerAction(period=3.0, condition=use_sip, actions=[ExecuteProcess(
        cmd=['bash', '-c',
             'for i in $(seq 30); do ros2 param load /disparity_node "$0" >/dev/null 2>&1 '
             '&& echo "[stereo.launch] loaded disparity settings from $0" && exit 0; sleep 1; done; '
             'echo "[stereo.launch] could not load disparity settings from $0"; exit 1',
             arg('disparity_params')],
        name='load_disparity_params', output='screen')])

    pitch_rad = PythonExpression([arg('camera_pitch_deg'), ' * 0.017453292519943295'])
    tf_mount = Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera_mount',
                    arguments=['--x', arg('camera_x'), '--y', arg('camera_y'), '--z', arg('camera_z'),
                               '--pitch', pitch_rad, '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
                    condition=live)
    tf_optical = Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera_optical',
                      arguments=['--yaw', '-1.5707963', '--roll', '-1.5707963',
                                 '--frame-id', 'camera_link', '--child-frame-id', 'stereo_left_optical'],
                      condition=live_webcams)

    want_remote = PythonExpression(["'", arg('remote_view'), "'.lower() == 'true'"])
    remote = ExecuteProcess(cmd=['python3', os.path.join(SCRIPTS, 'remote_view.py')],
                            name='remote_view', output='screen',
                            condition=IfCondition(PythonExpression([want_remote, ' and ', webcams])))
    remote_rs = ExecuteProcess(
        cmd=['python3', os.path.join(SCRIPTS, 'remote_view.py'), '--ros-args',
             '-p', 'image_topic:=/camera/camera/color/image_raw',
             '-p', 'depth_topic:=/camera/camera/depth/image_rect_raw'],
        name='remote_view', output='screen', condition=IfCondition(PythonExpression([want_remote, ' and ', realsense])))

    actions = args + [rs, capture, decompress, depth, depth_low, stereo, load_params, tf_mount, tf_optical,
                      remote, remote_rs]
    try:
        get_package_share_directory('foxglove_bridge')
        actions.append(Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
                            parameters=[{'port': 8765}], condition=IfCondition(arg('foxglove'))))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='foxglove_bridge is not installed; skipping it '
                                   '(sudo apt install ros-humble-foxglove-bridge)'))
    return LaunchDescription(actions)
