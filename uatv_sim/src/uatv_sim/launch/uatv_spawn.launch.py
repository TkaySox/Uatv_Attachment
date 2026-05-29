import os
import xacro
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    uatv_description_path = os.path.join(
        get_package_share_directory('uatv_description'))

    uatv_sim_path = os.path.join(
        get_package_share_directory('uatv_sim'))

    world_file = os.path.join(uatv_sim_path, 'worlds', 'empty_world.sdf')

    gazebo_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(uatv_sim_path, 'worlds'), ':' +
            str(Path(uatv_description_path).parent.resolve())
        ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch'), '/gz_sim.launch.py']),
        launch_arguments=[
            ('gz_args', [world_file, ' -v 4 -r -s'])
        ])

    xacro_file = os.path.join(uatv_description_path, 'robots', 'uatv.urdf.xacro')
    doc = xacro.process_file(xacro_file, mappings={'use_sim': 'true'})
    robot_desc = doc.toprettyxml(indent='  ')
    params = {'robot_description': robot_desc, 'use_sim_time': True}

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-string', robot_desc,
                   '-x', '0.0', '-y', '0.0', '-z', '0.07',
                   '-R', '0.0', '-P', '0.0', '-Y', '0.0',
                   '-name', 'uatv',
                   '-allow_renaming', 'false'],
    )

    load_joint_state_controller = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
                 'joint_state_broadcaster'],
            output='screen'
        )]
    )

    load_ackermann_controller = TimerAction(
        period=20.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
                 'ackermann_steering_controller'],
            output='screen'
        )]
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(uatv_sim_path, 'config', 'ros_gz_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
            'qos_overrides./tf_static.publisher.reliability': 'reliable',
            'qos_overrides./tf.publisher.durability': 'volatile',
            'qos_overrides./tf.publisher.reliability': 'reliable',
        }],
        output='screen'
    )

    # Fallback odometry publisher (fuses IMU yaw + wheel velocity)
    odom_publisher = TimerAction(
        period=22.0,
        actions=[Node(
            package='velocity_pub',
            executable='odom_publisher.py',
            name='odom_publisher',
            output='screen',
            parameters=[{'use_sim_time': True}],
        )]
    )

    # Robot localization EKF (fuses /odom_fused + /imu, publishes odom->base_footprint TF)
    ekf_node = TimerAction(
        period=24.0,
        actions=[Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                os.path.join(uatv_description_path, 'config', 'ekf.yaml'),
                {'use_sim_time': True}
            ],
        )]
    )

    return LaunchDescription([
        gazebo_resource_path,
        gazebo,
        node_robot_state_publisher,
        gz_spawn_entity,
        bridge,
        load_joint_state_controller,
        load_ackermann_controller,
        odom_publisher,
        ekf_node,
    ])
