"""Everything for crop-row following except the driving: camera, depth, row follower, remote view.

  ros2 launch launch/row_follow.launch.py camera_z:=0.185 camera_pitch_deg:=11.5

Starts:
  - ugv_stereo's launch/stereo.launch.py: the RealSense D435i (15 Hz depth, no colour), the camera position on the robot, remote view and the Foxglove bridge
  - corridor_follower.py with config/row_params.yaml, told the same camera height and tilt

The car is driven separately by scripts/row_drive.py in its own terminal (its keyboard is the
stop control). See FIELD_GUIDE.md. Run from the ugv_corridor_following folder.
"""
import os

from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
CONFIGS = os.path.join(HERE, '..', 'ugv_stereo', 'config')
STEREO = os.path.join(HERE, '..', 'ugv_stereo', 'launch', 'stereo.launch.py')


def generate_launch_description():
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('camera_z', default_value='0.185', description='m, camera lens above the furrow floor'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='11.5', description='degrees the camera tilts down'),
        DeclareLaunchArgument('camera_x', default_value='0.20', description='m, camera ahead of the robot centre'),
        DeclareLaunchArgument('camera_y', default_value='0.0', description='m, camera left of the centre line'),
        DeclareLaunchArgument('depth', default_value='row', description='row = 15 Hz depth, no colour; '
                              'low = 6 Hz, no colour (least power); colour = 15 Hz with colour'),
        DeclareLaunchArgument('follower', default_value='walls', description='walls = raised sides (corridor_follower.py); '
                              'field = straw furrow between green beds, depth + colour (row_fusion.py)'),
        DeclareLaunchArgument('field_params', default_value=os.path.join(HERE, 'config', 'field_params.yaml')),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('remote_view', default_value='true'),
        DeclareLaunchArgument('row_params', default_value=os.path.join(HERE, 'config', 'row_params.yaml')),
    ]
    rs_params = PythonExpression([
        "'", os.path.join(CONFIGS, ''), "' + {'row': 'realsense_row.yaml', 'low': 'realsense_low_power.yaml', "
        "'colour': 'realsense.yaml', 'field': 'realsense_field.yaml'}['",
        PythonExpression(["'field' if '", arg('follower'), "' == 'field' else '", arg('depth'), "'"]), "']"])
    is_field = PythonExpression(["'", arg('follower'), "' == 'field'"])
    stereo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(STEREO),
        launch_arguments={'camera': 'realsense', 'realsense_params': rs_params, 'camera_z': arg('camera_z'),
                          'camera_pitch_deg': arg('camera_pitch_deg'), 'camera_x': arg('camera_x'),
                          'camera_y': arg('camera_y'), 'foxglove': arg('foxglove'),
                          'remote_view': arg('remote_view')}.items())
    follower = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'scripts', 'corridor_follower.py'), '--ros-args',
             '--params-file', arg('row_params'),
             # as floats: '25' would be an integer, which the follower's float parameters refuse
             '-p', ['camera_height:=', PythonExpression(['float(', arg('camera_z'), ')'])],
             '-p', ['camera_pitch_deg:=', PythonExpression(['float(', arg('camera_pitch_deg'), ')'])]],
        # One maths thread: NumPy's OpenBLAS otherwise spreads every small matrix operation
        # over all eight cores and spins while waiting (measured: 545% CPU, big cores 91% busy,
        # enough to brown out the Pi on a power bank) for no gain in speed.
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'},
        name='corridor_follower', output='screen', condition=UnlessCondition(is_field))
    field = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'scripts', 'row_fusion.py'), '--ros-args', '--params-file', arg('field_params'),
             '-p', ['camera_height:=', PythonExpression(['float(', arg('camera_z'), ')'])]],
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'},
        name='row_fusion', output='screen', condition=IfCondition(is_field))
    return LaunchDescription(args + [stereo, follower, field])
