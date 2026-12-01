"""Everything for map navigation except the driving: camera, furrow follower, ground odometry.

  ros2 launch launch/field_nav.launch.py camera_z:=0.17 camera_pitch_deg:=10.9

Starts:
  - ugv_corridor_following/launch/row_follow.launch.py with follower:=field (RealSense depth +
    colour + IMU, row_fusion.py publishing /corridor/state, remote view, Foxglove)
  - scripts/ground_odometry.py publishing /ugv/odom, told the same camera height and position

The car is driven separately by scripts/lane_mission.py in its own terminal (its keyboard is
the stop control). Run from the ugv_navigation folder.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
ROW = os.path.join(HERE, '..', 'ugv_corridor_following', 'launch', 'row_follow.launch.py')


def generate_launch_description():
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('camera_z', default_value='0.17', description='m, camera lens above the furrow floor'),
        DeclareLaunchArgument('camera_pitch_deg', default_value='10.9', description='degrees the camera tilts down'),
        DeclareLaunchArgument('camera_x', default_value='0.20', description='m, camera ahead of the robot centre'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('remote_view', default_value='true'),
    ]
    row = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ROW),
        launch_arguments={'follower': 'field', 'camera_z': arg('camera_z'), 'camera_pitch_deg': arg('camera_pitch_deg'),
                          'camera_x': arg('camera_x'), 'foxglove': arg('foxglove'),
                          'remote_view': arg('remote_view')}.items())
    odom = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'scripts', 'ground_odometry.py'), '--ros-args',
             '-p', ['camera_height:=', PythonExpression(['float(', arg('camera_z'), ')'])],
             '-p', ['camera_x:=', PythonExpression(['float(', arg('camera_x'), ')'])]],
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'},
        name='ground_odometry', output='screen')
    return LaunchDescription(args + [row, odom])
