import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('gesture_arm_sim')

    # Files
    arm_xacro = os.path.join(pkg_share, 'urdf', 'gesture_arm.urdf.xacro')
    car_xacro = os.path.join(pkg_share, 'urdf', 'delivery_car.urdf.xacro')
    car_sdf = os.path.join(pkg_share, 'models', 'delivery_car', 'model.sdf')
    world_file = os.path.join(pkg_share, 'worlds', 'warehouse_world.sdf')

    # Descriptions
    loading_arm_description = xacro.process_file(
        arm_xacro, mappings={'namespace': 'loading_arm'}
    ).toxml()

    unloading_arm_description = xacro.process_file(
        arm_xacro, mappings={'namespace': 'unloading_arm'}
    ).toxml()

    car_description = xacro.process_file(car_xacro).toxml()

    # Robot State Publisher for Loading Arm
    rsp_loading_arm = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='rsp_loading_arm',
        namespace='loading_arm',
        output='screen',
        parameters=[{
            'robot_description': loading_arm_description,
            'frame_prefix': 'loading_arm/',
            'use_sim_time': True,
        }],
    )

    # Robot State Publisher for Unloading Arm
    rsp_unloading_arm = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='rsp_unloading_arm',
        namespace='unloading_arm',
        output='screen',
        parameters=[{
            'robot_description': unloading_arm_description,
            'frame_prefix': 'unloading_arm/',
            'use_sim_time': True,
        }],
    )

    # Robot State Publisher for Car
    rsp_car = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='rsp_car',
        output='screen',
        remappings=[
            ('/robot_description', '/car_description'),
        ],
        parameters=[{'robot_description': car_description, 'use_sim_time': True}],
    )

    # Static TF from map to each arm's base_link
    tf_loading_arm = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_loading_arm_base',
        arguments=['--x', '3.12', '--y', '2.54', '--z', '0.0',
                   '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                   '--frame-id', 'map', '--child-frame-id', 'loading_arm/base_link'],
        parameters=[{'use_sim_time': True}],
    )

    tf_unloading_arm = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_unloading_arm_base',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                   '--frame-id', 'map', '--child-frame-id', 'unloading_arm/base_link'],
        parameters=[{'use_sim_time': True}],
    )

    # Launch Gazebo Sim with Expanded Warehouse World
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
    )

    # Spawn Loading Arm (Station 1: Inbound Bay at 3.12, 2.54, 0.0)
    spawn_loading_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', loading_arm_description,
            '-name', 'loading_arm',
            '-x', '3.12',
            '-y', '2.54',
            '-z', '0.0'
        ],
        output='screen',
    )

    # Spawn Unloading Arm (Station 2: Outbound Bay at 0.0, 0.0, 0.0)
    spawn_unloading_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', unloading_arm_description,
            '-name', 'unloading_arm',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0'
        ],
        output='screen',
    )

    # Spawn Delivery Car AMR at Loading Dock 1 (3.60, 2.80, 0.01, yaw 3.14159)
    spawn_car = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', car_sdf,
            '-name', 'delivery_car',
            '-x', '3.60',
            '-y', '2.80',
            '-z', '0.01',
            '-Y', '3.14159'
        ],
        output='screen',
    )

    # ROS <-> Gazebo Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen',
    )

    # Spawners for Loading Arm (/loading_arm/controller_manager)
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/loading_arm/controller_manager'],
        output='screen',
    )
    load_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '-c', '/loading_arm/controller_manager'],
        output='screen',
    )
    load_grip = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '-c', '/loading_arm/controller_manager'],
        output='screen',
    )

    # Spawners for Unloading Arm (/unloading_arm/controller_manager)
    unload_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/unloading_arm/controller_manager'],
        output='screen',
    )
    unload_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '-c', '/unloading_arm/controller_manager'],
        output='screen',
    )
    unload_grip = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '-c', '/unloading_arm/controller_manager'],
        output='screen',
    )

    delayed_spawners = TimerAction(
        period=4.0,
        actions=[
            load_jsb, load_arm, load_grip,
            unload_jsb, unload_arm, unload_grip,
        ],
    )

    arm_server = Node(
        package='gesture_arm_sim',
        executable='arm_pick_place_server.py',
        name='arm_pick_place_server',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    delayed_arm_server = TimerAction(
        period=8.0,
        actions=[arm_server],
    )

    return LaunchDescription([
        rsp_loading_arm,
        rsp_unloading_arm,
        rsp_car,
        tf_loading_arm,
        tf_unloading_arm,
        gazebo,
        spawn_loading_arm,
        spawn_unloading_arm,
        spawn_car,
        bridge,
        delayed_spawners,
        delayed_arm_server,
    ])
