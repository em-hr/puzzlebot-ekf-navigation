
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Nodo EKF
        Node(
            package='final_challenge',
            executable='ekf',
            name='localization_ekf',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ),

        # robot_state_publisher (asumiendo que quieres visualizar el robot)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=['$(find-pkg-share puzzlebot_description)/urdf/mcr2_robots/puzzlebot_jetson_lidar_ed.xacro']
        ),

        # RViz con configuración por defecto (puedes reemplazar por tu .rviz si tienes uno)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', '/home/jules/ros2_ws/src/final_challenge/rviz/odomonly.rviz']
        ),
    ])
