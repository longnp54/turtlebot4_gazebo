import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


ARGUMENTS = [
    DeclareLaunchArgument('model', default_value='standard',
                          choices=['standard', 'lite'],
                          description='TurtleBot4 model'),
    DeclareLaunchArgument('world', default_value='maze',
                          description='Gazebo world to load'),
    DeclareLaunchArgument('gui', default_value='false',
                          choices=['true', 'false']),
    DeclareLaunchArgument('rviz', default_value='true',
                          choices=['true', 'false']),
    DeclareLaunchArgument('slam', default_value='true',
                          choices=['true', 'false']),
    DeclareLaunchArgument('nav2', default_value='false',
                          choices=['true', 'false']),
    DeclareLaunchArgument('namespace', default_value=''),
    DeclareLaunchArgument('odom_topic', default_value='/odom'),
    DeclareLaunchArgument('imu_topic', default_value='/imu'),
    DeclareLaunchArgument('scan_topic', default_value='/scan'),
    DeclareLaunchArgument('publish_path', default_value='true'),
]

# ARGUMENTS = [
#     DeclareLaunchArgument('model', default_value='standard',
#                           choices=['standard', 'lite'],
#                           description='TurtleBot4 model'),
#     DeclareLaunchArgument('world', default_value='maze',
#                           choices=['maze', 'warehouse_imu'],
#                           description='Gazebo world to load'),
#     DeclareLaunchArgument('gui', default_value='false',
#                           choices=['true', 'false'],
#                           description='Start Gazebo client (UI) if true'),
#     DeclareLaunchArgument('rviz', default_value='true',
#                           choices=['true', 'false'],
#                           description='Start RViz automatically'),
#     DeclareLaunchArgument('slam', default_value='true',
#                           choices=['true', 'false'],
#                           description='Start SLAM processing'),
#     DeclareLaunchArgument('nav2', default_value='false',
#                           choices=['true', 'false'],
#                           description='Start Navigation2'),
#     DeclareLaunchArgument('namespace', default_value='',
#                           description='Robot namespace (useful for multi-robot setup)'),
#     DeclareLaunchArgument('odom_topic', default_value='/odom',
#                           description='Odometry topic name'),
#     DeclareLaunchArgument('imu_topic', default_value='/imu',
#                           description='IMU topic name'),
#     DeclareLaunchArgument('scan_topic', default_value='/scan',
#                           description='Laser scan topic name'),
#     DeclareLaunchArgument('publish_path', default_value='true',
#                           choices=['true', 'false'],
#                           description='Publish the robot path to RViz')
# ]

for pose_element in ['x', 'y', 'z', 'yaw']:
    ARGUMENTS.append(DeclareLaunchArgument(pose_element, default_value='0.0'))


def generate_launch_description():
    pkg_dsp = get_package_share_directory('dsp_ekf_fusion')
    pkg_tb4_gz_bringup = get_package_share_directory('turtlebot4_gz_bringup')

    # Prepend our worlds dir so Gazebo finds maze.sdf / warehouse_imu.sdf here first
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(pkg_dsp, 'worlds'), ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_tb4_gz_bringup, 'launch', 'turtlebot4_gz.launch.py'])
        ),
        launch_arguments=[
            ('model', LaunchConfiguration('model')),
            ('world', LaunchConfiguration('world')),
            ('rviz', LaunchConfiguration('rviz')),
            ('slam', LaunchConfiguration('slam')),
            ('nav2', LaunchConfiguration('nav2')),
            ('gui', LaunchConfiguration('gui')),
        ]
    )

    imu_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='imu_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[[
            '/world/', LaunchConfiguration('world'),
            '/model/turtlebot4/link/imu_link/sensor/imu/imu',
            '@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ]],
        remappings=[(
            ['/world/', LaunchConfiguration('world'),
             '/model/turtlebot4/link/imu_link/sensor/imu/imu'],
            '/imu',
        )],
    )

    ekf_node = Node(
        package='dsp_ekf_fusion',
        executable='ekf_fusion_node',
        name='dsp_ekf_fusion_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'odom_topic': LaunchConfiguration('odom_topic'),
            'imu_topic': LaunchConfiguration('imu_topic'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'publish_path': LaunchConfiguration('publish_path'),
        }],
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(gz_resource_path)
    ld.add_action(gazebo)
    ld.add_action(imu_bridge)
    ld.add_action(ekf_node)
    return ld
