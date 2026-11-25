from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    model = LaunchConfiguration('model'); sim = LaunchConfiguration('sim')
    urdf = PathJoinSubstitution([FindPackageShare('rs_description'), 'urdf', [model, '.urdf.xacro']])
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='diff_mid360'),
        DeclareLaunchArgument('sim', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf, ' sim:=', sim]), value_type=str),
            'use_sim_time': sim}]),
    ])
