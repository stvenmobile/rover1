"""slam.launch.py - RPLidar A1 + slam_toolbox (online async mapping) for rover1.

Start the rover first (T1), then this (T2):
  ros2 launch rover1_bringup rover1.launch.py            # or ekf:=true to fuse the IMU
  ros2 launch rover1_bringup slam.launch.py
  ros2 launch rover1_bringup slam.launch.py lidar:=false  # lidar already running in another terminal

use_sim_time is forced to false. On Humble slam_toolbox's online_async_launch.py defaults it to true,
so slam_toolbox waits for a /clock nobody publishes, never creates the map frame and drops every scan
("Frame [map] does not exist"). That was the problem in the first SLAM attempt.

slam_toolbox's own mapper_params_online_async.yaml already matches rover1 (base_frame base_footprint,
odom_frame odom, scan_topic /scan). Pass slam_params_file:=<file> to use another one.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    slam_pkg = FindPackageShare('slam_toolbox')
    lidar_pkg = FindPackageShare('rplidar_ros')

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([lidar_pkg, 'launch', 'rplidar_a1_launch.py'])),
        launch_arguments={
            'serial_port': LaunchConfiguration('lidar_port'),
            'frame_id': 'laser',
        }.items(),
        condition=IfCondition(LaunchConfiguration('lidar')),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([slam_pkg, 'launch', 'online_async_launch.py'])),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': LaunchConfiguration('slam_params_file'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true',
                              description='Start the RPLidar A1 driver (false if it already runs elsewhere)'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar',
                              description='udev name from /etc/udev/rules.d/99-rplidar.rules'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=PathJoinSubstitution(
                                  [slam_pkg, 'config', 'mapper_params_online_async.yaml']),
                              description='slam_toolbox parameters'),
        lidar,
        slam,
    ])
