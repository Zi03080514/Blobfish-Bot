import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('blobfish_base')
    default_slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    port_arg = DeclareLaunchArgument('port', default_value='/dev/ttyAMA0')
    laser_yaw_arg = DeclareLaunchArgument('laser_yaw', default_value='0.0')
    use_lidar_arg = DeclareLaunchArgument('use_lidar', default_value='true')
    use_slam_arg = DeclareLaunchArgument('use_slam', default_value='true')
    use_foxglove_arg = DeclareLaunchArgument('use_foxglove', default_value='true')
    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
    )

    base_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'base_driver.launch.py')
        ),
        launch_arguments={'port': LaunchConfiguration('port')}.items(),
    )

    base_to_laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=[
            '--x', '-0.04',
            '--y', '0.0',
            '--z', '0.145',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', LaunchConfiguration('laser_yaw'),
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser',
        ],
    )

    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rplidar_ros'),
                'launch',
                'rplidar_c1_launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('use_lidar')),
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('slam_toolbox'),
                'launch',
                'online_async_launch.py',
            ])
        ),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_slam')),
    )

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        parameters=[{'port': 8765}],
        condition=IfCondition(LaunchConfiguration('use_foxglove')),
    )

    return LaunchDescription([
        port_arg,
        laser_yaw_arg,
        use_lidar_arg,
        use_slam_arg,
        use_foxglove_arg,
        slam_params_arg,
        base_driver,
        base_to_laser_tf,
        rplidar,
        slam_toolbox,
        foxglove_bridge,
    ])
