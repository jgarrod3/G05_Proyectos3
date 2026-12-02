import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('jetbot_pro_ros2'),
                             'launch', 'jetbot.py')
            )
        ),

        Node(
            package='g05_prii3_move_jetbot',
            executable='draw_number',
            name='draw_number',
            output='screen',
            # El dibujo pasa por obstacle_avoidance, que es quien publica en /cmd_vel
            remappings=[
                ('/cmd_vel', '/cmd_vel_dibujo')
            ]
        ),

        Node(
            package='g05_prii3_move_jetbot',
            executable='obstacle_avoidance',
            name='obstacle_avoidance',
            output='screen'
        ),
    ])