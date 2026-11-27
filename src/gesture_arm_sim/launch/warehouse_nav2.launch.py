import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('gesture_arm_sim')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    # Defaults
    default_map = os.path.join(pkg_share, 'maps', 'warehouse_map.yaml')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(pkg_share, 'rviz', 'warehouse_nav2.rviz')

    # Launch Configurations
    map_file = LaunchConfiguration('map', default=default_map)
    params_file = LaunchConfiguration('params_file', default=default_params)
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    rviz_config = LaunchConfiguration('rviz_config', default=default_rviz)
    rqt_camera = LaunchConfiguration('rqt_camera', default='true')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Path to 2D occupancy grid map YAML',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to Nav2 params YAML',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (from Gazebo)',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='Path to RViz configuration file',
        ),
        DeclareLaunchArgument(
            'rqt_camera',
            default_value='true',
            description='Open rqt_image_view for live robot camera feed',
        ),

        # Nav2 Stack Bringup
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file,
                'autostart': 'true',
            }.items(),
        ),

        # RViz2 with Nav2 Dashboard
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),

        # Live Robot Camera Feed in rqt_image_view
        Node(
            condition=IfCondition(rqt_camera),
            package='rqt_image_view',
            executable='rqt_image_view',
            name='rqt_image_view',
            arguments=['/camera/image_raw'],
            output='screen',
        ),
    ])
