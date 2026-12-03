import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('cac_slam_bringup')
    arena_filter_yaml = os.path.join(
        pkg_share, 'config', 'arena_scan_filter.yaml'
    )
    ekf_global_yaml = os.path.join(pkg_share, 'config', 'ekf_global.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mock_sensors = LaunchConfiguration('use_mock_sensors')
    

    rtabmap_params = {
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',
        'map_frame_id': 'map',
        'use_sim_time': use_sim_time,
        'subscribe_stereo': True,
        'subscribe_depth': False,
        'subscribe_scan': True,
        'approx_sync': True,
        'approx_sync_max_interval': 0.05,
        'topic_queue_size': 20,
        'sync_queue_size': 20,
        'publish_tf': (
            False  # Disabled: ekf_global_node owns map -> odom TF broadcast
        ),
        'wait_for_transform': 0.2,
        # RTAB-Map Core String Parameters
        'Reg/Strategy': '2',  # Visual + LiDAR ICP
        'Reg/Force3DoF': 'true',  # 2D planar constraint
        'Optimizer/Slam2D': 'true',
        'RGBD/NeighborLinkRefining': 'true',
        'RGBD/ProximityBySpace': 'true',  # Reverse travel loop closure
        'RGBD/ProximityPathMaxNeighbors': '10',
        'RGBD/LinearUpdate': '0.10',
        'RGBD/AngularUpdate': '0.10',
        'Rtabmap/DetectionRate': '2.0',  # 2 Hz saves Jetson compute
        'Vis/MaxDepth': '3.0',  # Ignore distant arena walls
        'Vis/MaxFeatures': '600',
        'Grid/Sensor': '2',  # Fuse LiDAR + Stereo cloud
        'Grid/CellSize': '0.05',
        'Grid/RangeMax': '3.0',
        'Grid/MaxGroundAngle': '35.0',
        'Grid/MinClusterSize': '5',
        'Mem/IncrementalMemory': 'true',
    }

    rtabmap_remappings = [
        ('left/image_rect', '/stereo/left/image_rect_color'),
        ('right/image_rect', '/stereo/right/image_rect_color'),
        ('left/camera_info', '/stereo/left/camera_info'),
        ('right/camera_info', '/stereo/right/camera_info'),
        ('scan', '/scan_filtered'),
        ('odom', '/vio/odom'),
        ('map', '/map'),
        ('localization_pose', '/localization_pose'),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_mock_sensors', default_value='false'),
        # 1. Static TF Publishers (Update x, y, z, yaw, pitch, roll with measured rover values)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_footprint_to_base_link',
            arguments=[
                '--x',
                '0.0',
                '--y',
                '0.0',
                '--z',
                '0.15',
                '--yaw',
                '0.0',
                '--pitch',
                '0.0',
                '--roll',
                '0.0',
                '--frame-id',
                'base_footprint',
                '--child-frame-id',
                'base_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_stereo',
            arguments=[
                '--x',
                '0.45',
                '--y',
                '0.0',
                '--z',
                '0.40',
                '--yaw',
                '0.0',
                '--pitch',
                '0.30',
                '--roll',
                '0.0',
                '--frame-id',
                'base_link',
                '--child-frame-id',
                'stereo_camera_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_lidar',
            arguments=[
                '--x',
                '0.50',
                '--y',
                '0.0',
                '--z',
                '0.25',
                '--yaw',
                '0.0',
                '--pitch',
                '0.0',
                '--roll',
                '0.0',
                '--frame-id',
                'base_link',
                '--child-frame-id',
                'lidar_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_imu',
            arguments=[
                '--x',
                '0.0',
                '--y',
                '0.0',
                '--z',
                '0.20',
                '--yaw',
                '0.0',
                '--pitch',
                '0.0',
                '--roll',
                '0.0',
                '--frame-id',
                'base_link',
                '--child-frame-id',
                'imu_link',
            ],
        ),
        # 2. IMU Filter (Magnetometer disabled per CAC 2027 rules)
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            parameters=[{
                'use_mag': False,
                'publish_tf': False,
                'world_frame': 'enu',
            }],
            remappings=[('/imu/data_raw', '/imu/raw')],
        ),
        # 3. Arena-boundary LiDAR filter (/scan -> /scan_filtered)
        Node(
            package='cac_slam_bringup',
            executable='arena_scan_filter',
            name='arena_scan_filter',
            output='screen',
            parameters=[arena_filter_yaml, {'use_sim_time': use_sim_time}],
        ),
        # 4. Global EKF Node (Fuses VIO + Starting-Zone ArUco + RTAB-Map Pose -> map->odom)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_global_node',
            output='screen',
            parameters=[ekf_global_yaml, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', '/odometry/global')],
        ),
        # 5. RTAB-Map SLAM Node
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[rtabmap_params],
            remappings=rtabmap_remappings,
            arguments=['--delete_db_on_start'],
        ),
        # 6. Crater-to-Costmap Bridge (/perception/craters -> /perception/craters_cloud for Nav2)
        Node(
            package='cac_slam_bringup',
            executable='crater_costmap_bridge',
            name='crater_costmap_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'default_crater_radius': 0.25,
                'obstacle_height': 0.25,
            }],
        ),
        # 7. Mock sensors (testing only; off by default)
        Node(
            package='cac_slam_bringup',
            executable='mock_rover_sensors',
            name='mock_rover_sensors',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(use_mock_sensors),
        ),

    ])
