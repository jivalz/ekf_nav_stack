import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Localization + A* + MPC on the robot. Send goals with RViz "2D Goal Pose"."""
    map_file = LaunchConfiguration('map_file')
    safety_margin = LaunchConfiguration('safety_margin')
    rviz_config = os.path.join(get_package_share_directory('global_planner'), 'rviz', 'nav_hardware.rviz')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ekfslam'), 'launch', 'ekf_loc.launch.py')),
        launch_arguments={'map_file': map_file, 'rviz': 'false'}.items())

    astar = Node(
        package='global_planner', executable='astar_hardware', name='astar_planner', output='screen',
        parameters=[{
            'map_file': map_file,
            'ground_truth_landmarks': [0.0, 0.0, -0.425, 0.50],
            'landmark_radius': 0.10,
            'arena_min_x': -0.925, 'arena_max_x': 0.925,
            'arena_min_y': -1.0, 'arena_max_y': 1.0,
            # 29.7 x 29.7 cm robot: half-width for cylinders (fits the 45.6 cm gap),
            # corner radius for walls and for turning on the spot at the goal
            'robot_half_width': 0.1485,
            'robot_corner_radius': 0.21,
            'safety_margin': safety_margin,
            'soft_band': 0.08,
            'soft_weight': 2.0,
        }])

    mpc = Node(
        package='global_planner', executable='mpc_hardware', name='mpc_controller', output='screen',
        parameters=[{
            'v_max': 0.12,
            'w_max': 0.9,
            'wheel_v_max': 0.21,
            'track_width': 0.239,
            'goal_tolerance': 0.03,
            'goal_tolerance_end': 0.05,
            'yaw_tolerance': 0.06,
        }])

    # Records every goal (end error, cross-track error, MPC solve times, trajectory) for the docs
    metrics = Node(package='global_planner', executable='nav_metrics_logger', name='nav_metrics_logger',
                   output='screen', condition=IfCondition(LaunchConfiguration('metrics')))

    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                arguments=['-d', rviz_config])

    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value='',
                              description='Saved SLAM map (yaml). Empty = measured landmark positions'),
        DeclareLaunchArgument('safety_margin', default_value='0.02',
                              description='Extra clearance (m) beyond the robot footprint'),
        DeclareLaunchArgument('metrics', default_value='true',
                              description='Log per-goal metrics to src/evaluation/hardware_runs'),
        localization, astar, mpc, metrics, rviz,
    ])
