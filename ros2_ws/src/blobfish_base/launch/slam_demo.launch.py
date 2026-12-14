import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('blobfish_base')
    default_slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')
    default_joy_params = os.path.join(pkg_share, 'config', 'teleop_joy.yaml')
    urdf_path = os.path.join(pkg_share, 'urdf', 'blobfish_bot.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    port_arg = DeclareLaunchArgument('port', default_value='/dev/ttyAMA0')
    use_base_arg = DeclareLaunchArgument('use_base', default_value='true')
    use_lidar_arg = DeclareLaunchArgument('use_lidar', default_value='true')
    use_slam_arg = DeclareLaunchArgument('use_slam', default_value='true')
    use_foxglove_arg = DeclareLaunchArgument('use_foxglove', default_value='true')
    use_joy_arg = DeclareLaunchArgument('use_joy', default_value='false')
    use_safety_stop_arg = DeclareLaunchArgument('use_safety_stop', default_value='true')
    slam_params_arg = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
    )
    joy_params_arg = DeclareLaunchArgument(
        'joy_params_file',
        default_value=default_joy_params,
    )

    base_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'base_driver.launch.py')
        ),
        launch_arguments={'port': LaunchConfiguration('port')}.items(),
        condition=IfCondition(LaunchConfiguration('use_base')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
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

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[LaunchConfiguration('joy_params_file')],
        condition=IfCondition(LaunchConfiguration('use_joy')),
    )

    safety_stop_node = Node(
        package='blobfish_base',
        executable='safety_stop_node',
        name='safety_stop_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_safety_stop')),
    )

    teleop_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[LaunchConfiguration('joy_params_file')],
        remappings=[
            (
                'cmd_vel',
                PythonExpression([
                    "'cmd_vel_raw' if '",
                    LaunchConfiguration('use_safety_stop'),
                    "'.lower() == 'true' else 'cmd_vel'",
                ]),
            )
        ],
        condition=IfCondition(LaunchConfiguration('use_joy')),
    )

    return LaunchDescription([
        port_arg,
        use_base_arg,
        use_lidar_arg,
        use_slam_arg,
        use_foxglove_arg,
        use_joy_arg,
        use_safety_stop_arg,
        slam_params_arg,
        joy_params_arg,
        base_driver,
        robot_state_publisher,
        rplidar,
        slam_toolbox,
        foxglove_bridge,
        safety_stop_node,
        joy_node,
        teleop_joy_node,
    ])
