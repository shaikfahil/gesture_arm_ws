import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('gesture_arm_sim')
    xacro_file = os.path.join(pkg_share, 'urdf', 'gesture_arm.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'pick_place_world.sdf')

    robot_description = xacro.process_file(xacro_file).toxml()

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
    )

    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', robot_description, '-name', 'gesture_arm', '-z', '0.0'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )

    gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller'],
        output='screen',
    )

    delayed_spawners = TimerAction(
        period=3.0,
        actions=[jsb_spawner, arm_spawner, gripper_spawner],
    )

    return LaunchDescription([
        rsp,
        gazebo,
        spawn_arm,
        bridge,
        delayed_spawners,
    ])
