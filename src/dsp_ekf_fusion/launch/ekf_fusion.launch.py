from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

import os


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
        DeclareLaunchArgument('localization', default_value='false',
                          choices=['true', 'false']),
    DeclareLaunchArgument('namespace', default_value=''),
    DeclareLaunchArgument('odom_topic', default_value='/odom'),
    DeclareLaunchArgument('imu_topic', default_value='/imu'),
    DeclareLaunchArgument('scan_topic', default_value='/scan'),
    DeclareLaunchArgument('publish_path', default_value='true'),
]

for pose_element in ['x', 'y', 'z', 'yaw']:
    ARGUMENTS.append(DeclareLaunchArgument(pose_element, default_value='0.0'))


def generate_launch_description():
    pkg_tb4_gz_bringup = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_dsp = get_package_share_directory('dsp_ekf_fusion')
    config_file = os.path.join(pkg_dsp, 'config', 'controller.yaml')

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
            ('localization', LaunchConfiguration('localization')),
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

    occupancy_grid_node = Node(
        package='dsp_ekf_fusion',
        executable='occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'inflation_radius_m': 0.40,
        }],
    )

    astar_planner_node = Node(
        package='dsp_ekf_fusion',
        executable='astar_planner_node',
        name='astar_planner_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }],
    )

    dwa_planner_node = Node(
        package='dsp_ekf_fusion',
        executable='dwa_planner_node',
        name='dwa_planner_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'collision_cost_threshold': 75,
        }],
    )

    goal_handler_node = Node(
        package='dsp_ekf_fusion',
        executable='goal_handler_node',
        name='goal_handler_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }],
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(gazebo)
    ld.add_action(imu_bridge)
    goal_handler_node = Node(
        package='dsp_ekf_fusion',
        executable='goal_handler_node',
        name='goal_handler_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
        }],
    )

    ld.add_action(occupancy_grid_node)
    ld.add_action(astar_planner_node)
    ld.add_action(dwa_planner_node)
    ld.add_action(goal_handler_node)
    ld.add_action(ekf_node)
    return ld
