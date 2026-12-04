"""web.launch.py - rover1 web page: camera, drive buttons and camera tilt.

  ros2 launch rover1_web web.launch.py                 # then open http://<jetson>:8080
  ros2 launch rover1_web web.launch.py port:=8000 camera:=test

Start the rover first (ros2 launch rover1_bringup rover1.launch.py) so /cmd_vel and /camera_tilt are handled.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        'port': ('8080', 'HTTP port'),
        'camera': ('argus', "'argus' (IMX219 via nvarguscamerasrc), 'test' (test pattern) or 'none'"),
        'width': ('640', 'stream width'),
        'height': ('480', 'stream height'),
        'fps': ('15', 'stream frames per second'),
        'max_linear': ('0.30', 'm/s at full stick'),
        'max_angular': ('2.0', 'rad/s at full stick'),
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()] + [
            Node(
                package='rover1_web',
                executable='web_teleop',
                name='rover1_web',
                output='screen',
                parameters=[{
                    'port': LaunchConfiguration('port'),
                    'camera': LaunchConfiguration('camera'),
                    'width': LaunchConfiguration('width'),
                    'height': LaunchConfiguration('height'),
                    'fps': LaunchConfiguration('fps'),
                    'max_linear': LaunchConfiguration('max_linear'),
                    'max_angular': LaunchConfiguration('max_angular'),
                }],
            ),
        ])
