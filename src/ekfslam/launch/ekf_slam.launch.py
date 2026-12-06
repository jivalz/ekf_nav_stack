import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ekfslam_dir = get_package_share_directory('ekfslam')
    robot_desc_dir = get_package_share_directory('my_robot_description')

    # RViz config
    rviz_config = os.path.join(ekfslam_dir, 'rviz', 'ekf_slam.rviz')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    save_map_dir = LaunchConfiguration('save_map_dir', default='/home/jival/ekf_nav_stack/src/saved_maps')

    # EKF SLAM hardware node
    ekf_node = Node(
        package='ekfslam',
        executable='ekf_hardware',
        name='ekfnode',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'save_map_dir': save_map_dir,
            'lidar_frame': 'lidar_link',
            'lidar_x': 0.0,
            'lidar_y': 0.0,
            'lidar_z': 0.21,
            'lidar_yaw': 0.0,
            # Start pose in the arena frame (origin = centre cylinder), facing the top wall
            'initial_x': -0.535,
            'initial_y': -0.61,
            'initial_theta': 1.5707963,
            # Cylinders are 20 cm diameter
            'cylinder_min_radius': 0.07,
            'cylinder_max_radius': 0.13,
            'landmark_radius': 0.10,
            'circle_fit_max_rms': 0.012,
            'jump_threshold': 0.15,
            'min_cluster_points': 5,
            'max_dropout_gap': 2,
            'min_valid_range': 0.15,
            'max_detection_range': 3.0,
            'meas_noise_range': 0.02,
            'meas_noise_bearing': 0.01,
            'meas_noise_radius': 0.02,
            'mahalanobis_threshold': 11.34,
            'min_detection_count': 3,
            'ground_truth_landmarks': [0.0, 0.0, -0.425, 0.50],
        }]
    )

    # EKF visualization node (publishes /slam_path and /slam_landmarks)
    ekf_viz_node = Node(
        package='ekfslam',
        executable='ekflocviz',
        name='ekflocviz',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'save_map_dir',
            default_value=save_map_dir,
            description='Directory to save maps'
        ),
        ekf_node,
        ekf_viz_node,
        rviz_node,
    ])