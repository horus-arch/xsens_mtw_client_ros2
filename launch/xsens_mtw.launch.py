"""Start the node of the Xsens MTw sensors, and by default connect and turn the data on."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Describe the arguments and the node."""
    return LaunchDescription(
        [
            DeclareLaunchArgument('namespace', default_value='/sensors'),
            DeclareLaunchArgument('name', default_value='xsens_mtw'),
            DeclareLaunchArgument(
                'config',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('xsens_mtw_client_ros2'), 'config', 'xsens_mtw.yaml']
                ),
                description='File with the settings',
            ),
            DeclareLaunchArgument(
                'autostart',
                default_value='true',
                description='Connect and turn the data on. false: you do the lifecycle steps',
            ),
            LifecycleNode(
                package='xsens_mtw_client_ros2',
                executable='xsens_mtw_node',
                namespace=LaunchConfiguration('namespace'),
                name=LaunchConfiguration('name'),
                parameters=[LaunchConfiguration('config')],
                autostart=LaunchConfiguration('autostart'),
                output='screen',
            ),
        ]
    )
