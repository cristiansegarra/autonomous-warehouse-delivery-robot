import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    warehouse_share = get_package_share_directory(
        'warehouse_robot'
    )

    ros_gz_sim_share = get_package_share_directory(
        'ros_gz_sim'
    )

    world_file = os.path.join(
        warehouse_share,
        'worlds',
        'warehouse_two_forklifts.sdf'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_share,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r -v 2 {world_file}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='warehouse_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/payload/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/payload/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/payload/state@std_msgs/msg/String[gz.msgs.StringMsg',

        ],
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        bridge
    ])
