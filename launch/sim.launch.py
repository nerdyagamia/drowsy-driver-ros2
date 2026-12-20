"""Full simulation: Gazebo kit car + highway + traffic, real laptop camera, ROS 2 logic.

  ros2 launch drowsy_car sim.launch.py                 # car ahead in LEFT lane -> pulls over right
  ros2 launch drowsy_car sim.launch.py traffic:=right  # pulls over left
  ros2 launch drowsy_car sim.launch.py traffic:=both   # no free lane -> stops in lane, hazards
  ros2 launch drowsy_car sim.launch.py traffic:=none rviz:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction, ExecuteProcess)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'drowsy_car'
# (name, x, y): the HC-SR04s sit on the REAR corners aimed 45 deg backward-outward (side
# mirrors), so they see a car in the next lane ~0.3-0.85 m BEHIND the ego. A car exactly
# alongside is in their blind spot (covered by blind_spot_hold). Same as standalone_sim.TRAFFIC_X.
TRAFFIC = {'left': ('traffic_left', -0.55, 0.5), 'right': ('traffic_right', -0.55, -0.5)}


def spawn_traffic(context):
    share = get_package_share_directory(PKG)
    sel = LaunchConfiguration('traffic').perform(context)
    lanes = {'left': ['left'], 'right': ['right'], 'both': ['left', 'right']}.get(sel, [])
    actions, names = [], []
    for lane in lanes:
        name, x, y = TRAFFIC[lane]
        names.append(name)
        actions.append(Node(package='ros_gz_sim', executable='create', output='screen',
                            arguments=['-world', 'highway', '-file', os.path.join(share, 'worlds', 'traffic_car.sdf'),
                                       '-name', name, '-x', str(x), '-y', str(y), '-z', '0.012']))
    actions.append(Node(package=PKG, executable='sim_traffic', output='screen',
                        parameters=[{'use_sim_time': True, 'cars': names or [''],
                                     'speed': 0.25}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    params = os.path.join(share, 'config', 'params.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'kit_car.urdf.xacro'), ' sim:=true']), value_type=str)

    def gazebo(context):
        headless = LaunchConfiguration('gui').perform(context).lower() in ('false', '0')
        world = os.path.join(share, 'worlds', 'highway.sdf')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                       'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ('-s ' if headless else '') + f'-r {world}',
                              'on_exit_shutdown': 'true'}.items())]
    gz = OpaqueFunction(function=gazebo)

    sim_time = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('traffic', default_value='left', description='left | right | both | none'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true', description='false = headless Gazebo'),
        DeclareLaunchArgument('sound', default_value='true', description='laptop alarm sound'),
        DeclareLaunchArgument('detector', default_value='true', description='run the camera node'),
        DeclareLaunchArgument('camera_index', default_value='0'),
        gz,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'highway', '-topic', 'robot_description', '-name', 'drowsy_car',
                        '-x', '0', '-y', '0', '-z', '0.01']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}, sim_time]),
        OpaqueFunction(function=spawn_traffic),
        Node(package=PKG, executable='sim_sonar', output='screen', parameters=[sim_time]),
        Node(package=PKG, executable='sim_blinker', output='screen', parameters=[sim_time]),
        Node(package=PKG, executable='controller', output='screen',
             parameters=[params, sim_time, {'autostart': True, 'autostart_delay': 6.0}]),
        Node(package=PKG, executable='alarm', output='screen',
             condition=IfCondition(LaunchConfiguration('sound'))),
        Node(package=PKG, executable='detector', output='screen',
             condition=IfCondition(LaunchConfiguration('detector')),
             parameters=[params, {'camera_index': LaunchConfiguration('camera_index')}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'config', 'car.rviz')],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz'))),
        # make the Gazebo camera chase the car
        TimerAction(period=5.0, actions=[
            ExecuteProcess(cmd=['gz', 'service', '-s', '/gui/follow/offset', '--reqtype', 'gz.msgs.Vector3d',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                                '--req', 'x: -0.9, y: -0.35, z: 0.55']),
            ExecuteProcess(cmd=['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                                '--req', 'data: "drowsy_car"']),
        ]),
    ])
