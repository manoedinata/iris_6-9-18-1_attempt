from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz = PathJoinSubstitution([FindPackageShare('fira_parking'), 'launch', 'rviz.launch.py'])
    # Anything other than "true" skips the teleop.
    use_teleop = PythonExpression(["'", LaunchConfiguration('use_teleop'), "'.lower() == 'true'"])
    return LaunchDescription([
        DeclareLaunchArgument('use_teleop', default_value='true'),
        IncludeLaunchDescription(rviz),
        Node(package='fira_perception', executable='realsense2pcl'),
        Node(package='fira_parking', executable='pcl_clustering'),
        Node(package='fira_parking', executable='parking_spot_detection'),
        Node(package='rqt_reconfigure', executable='rqt_reconfigure', output='log'),
        Node(package='fira_parking', executable='wasd_teleop', condition=IfCondition(use_teleop)),
    ])
