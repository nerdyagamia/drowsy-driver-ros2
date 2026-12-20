"""Real car: laptop camera + ROS 2 logic + ESP32 running micro-ROS (L298N, 2x HC-SR04).

  ros2 launch drowsy_car hardware.launch.py                         # ESP32 on USB (/dev/ttyUSB0)
  ros2 launch drowsy_car hardware.launch.py port:=/dev/ttyACM0
  ros2 launch drowsy_car hardware.launch.py transport:=udp          # ESP32 over WiFi (port 8888)

Press 's' in the camera window to start driving, space = emergency stop.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'drowsy_car'


def agent(context):
    transport = LaunchConfiguration('transport').perform(context)
    if transport == 'udp':
        args = ['udp4', '--port', LaunchConfiguration('udp_port').perform(context)]
    else:
        args = ['serial', '--dev', LaunchConfiguration('port').perform(context),
                '-b', LaunchConfiguration('baud').perform(context)]
    return [Node(package='micro_ros_agent', executable='micro_ros_agent', output='screen',
                 arguments=args + ['-v4'])]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    params = os.path.join(share, 'config', 'params.yaml')
    hw = os.path.join(share, 'config', 'hardware.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'kit_car.urdf.xacro'), ' sim:=false']), value_type=str)
    rviz = IfCondition(LaunchConfiguration('rviz'))
    return LaunchDescription([
        DeclareLaunchArgument('transport', default_value='serial', description='serial | udp'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        DeclareLaunchArgument('udp_port', default_value='8888'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('camera_index', default_value='0'),
        OpaqueFunction(function=agent),
        Node(package=PKG, executable='motor_mixer', output='screen', parameters=[hw]),
        Node(package=PKG, executable='controller', output='screen', parameters=[params, hw]),
        Node(package=PKG, executable='alarm', output='screen'),
        Node(package=PKG, executable='detector', output='screen',
             parameters=[params, {'camera_index': LaunchConfiguration('camera_index')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], condition=rviz),
        Node(package='joint_state_publisher', executable='joint_state_publisher', condition=rviz),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint'], condition=rviz),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'car.rviz')],
             condition=rviz),
    ])
