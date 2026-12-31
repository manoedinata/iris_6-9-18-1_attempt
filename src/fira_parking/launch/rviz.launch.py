from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('fira_parking'), 'rviz', 'parking.rviz'])
    # true matches the simulator; pass false on the real car.
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', config], output='log',
             # Reliable /tf stalls for up to 1 s while images are streaming; best effort does not.
             parameters=[{'use_sim_time': use_sim_time,
                          'qos_overrides./tf.subscription.reliability': 'best_effort'}]),
    ])
