"""CAC 2027 SLAM bringup, configured for the real rover (rover_link bridge + crater_map) and Damien's arena map.

    ros2 launch cac_slam_bringup cac_slam_bringup.launch.py start_x:=1.0 start_y:=1.0 start_heading_deg:=0
    ros2 launch cac_slam_bringup cac_slam_bringup.launch.py use_lidar:=true            # once the YDLidar is mounted
    ros2 launch cac_slam_bringup cac_slam_bringup.launch.py use_mock_sensors:=true     # offline test

Frames (REP-105):  map --ekf_global--> odom --ekf_local--> base_footprint --static--> base_link -->
                   stereo_camera_link -> cam0_optical_frame -> cam1_optical_frame,  laser_frame,  imu
`map` = Damien's config/arena.yaml ROS map: origin BOTTOM-left, +X right (9 m), +Y up (5 m).
Start pose arguments are in ARENA numbers (origin TOP-left, Y down, like the rule book and the berm target):
    map_x = start_x,  map_y = 5 - start_y,  map_yaw = -start_heading_deg  (heading of the CAMERA END, 0 = toward +X)
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch_ros.actions import Node

ARENA_H = 5.0      # Damien's arena.yaml: width_y


def _f(ctx, name):
    return float(ctx.launch_configurations[name])


def _b(ctx, name):
    return ctx.launch_configurations[name].lower() in ("1", "true", "yes")


def static_tf(name, parent, child, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0, quat=None):
    args = ["--x", str(x), "--y", str(y), "--z", str(z)]
    if quat:
        args += ["--qx", str(quat[0]), "--qy", str(quat[1]), "--qz", str(quat[2]), "--qw", str(quat[3])]
    else:
        args += ["--yaw", str(yaw), "--pitch", str(pitch), "--roll", str(roll)]
    args += ["--frame-id", parent, "--child-frame-id", child]
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, arguments=args)


def setup(ctx):
    share = get_package_share_directory("cac_slam_bringup")
    sim = {"use_sim_time": _b(ctx, "use_sim_time")}
    mock, lidar, stereo = _b(ctx, "use_mock_sensors"), _b(ctx, "use_lidar"), _b(ctx, "use_stereo")

    # start pose: arena numbers -> Damien's map frame
    mx, my = _f(ctx, "start_x"), ARENA_H - _f(ctx, "start_y")
    myaw = -math.radians(_f(ctx, "start_heading_deg"))
    initial = [mx, my, 0.0, 0.0, 0.0, myaw] + [0.0] * 9

    out = [LogInfo(msg=f"start pose in map frame: x={mx:.2f} y={my:.2f} yaw={math.degrees(myaw):.1f} deg "
                       f"| mock={mock} lidar={lidar} stereo={stereo}")]

    # 1. static transforms (MEASURE the values marked so on the rover)
    out += [
        static_tf("tf_footprint_to_base", "base_footprint", "base_link", z=_f(ctx, "base_z")),
        # camera: on the bot at (0, 0.375, 0.4-0.6 m) from the camera-end corner -> rover centre frame (0.85, 0, 0.5 - base_z)
        static_tf("tf_base_to_stereo", "base_link", "stereo_camera_link", x=_f(ctx, "cam_x"), y=_f(ctx, "cam_y"),
                  z=_f(ctx, "cam_z"), pitch=math.radians(_f(ctx, "cam_pitch_deg")), yaw=math.radians(_f(ctx, "cam_yaw_deg"))),
        static_tf("tf_stereo_to_cam0", "stereo_camera_link", "cam0_optical_frame", quat=(-0.5, 0.5, -0.5, 0.5)),
        static_tf("tf_cam0_to_cam1", "cam0_optical_frame", "cam1_optical_frame", x=0.063),
        static_tf("tf_base_to_laser", "base_link", "laser_frame", z=0.20),          # MEASURE (YDLidar frame_id)
        static_tf("tf_base_to_imu", "base_link", "imu", z=0.20),                    # MEASURE + IMU mount rotation
    ]
    if mock:   # her mock sensors use these frame names
        out += [static_tf("tf_base_to_lidar_mock", "base_link", "lidar_link", x=0.50, z=0.25),
                static_tf("tf_base_to_imu_mock", "base_link", "imu_link", z=0.20)]

    # 2. local EKF: odom -> base_footprint (the mock publishes that TF itself, so not in mock mode)
    if not mock:
        out.append(Node(package="robot_localization", executable="ekf_node", name="ekf_local_node", output="screen",
                        parameters=[os.path.join(share, "config", "ekf_local.yaml"), sim],
                        remappings=[("odometry/filtered", "/odometry/local"), ("set_pose", "/ekf_local/set_pose")]))

    # 3. global EKF: map -> odom, /odometry/global (crater_map: pose_topic /odometry/global, pose_frame global)
    out.append(Node(package="robot_localization", executable="ekf_node", name="ekf_global_node", output="screen",
                    parameters=[os.path.join(share, "config", "ekf_global.yaml"), sim, {"initial_state": initial}],
                    remappings=[("odometry/filtered", "/odometry/global"), ("set_pose", "/initialpose")]))

    # 4. lidar wall filter (/scan -> /scan_filtered), only with a lidar
    if lidar or mock:
        out.append(Node(package="cac_slam_bringup", executable="arena_scan_filter", name="arena_scan_filter",
                        output="screen", parameters=[os.path.join(share, "config", "arena_scan_filter.yaml"), sim]))

    # 5. RTAB-Map: needs a lidar and/or a WORKING stereo calibration (the current one is not usable, see REVIEW.md)
    if lidar or stereo:
        rtab = {
            "frame_id": "base_footprint", "odom_frame_id": "odom", "map_frame_id": "map",
            "subscribe_stereo": stereo, "subscribe_depth": False, "subscribe_scan": lidar,
            "approx_sync": True, "approx_sync_max_interval": 0.05, "topic_queue_size": 20, "sync_queue_size": 20,
            "publish_tf": False, "wait_for_transform": 0.2,
            "Reg/Strategy": "2" if (lidar and stereo) else ("1" if lidar else "0"),
            "Reg/Force3DoF": "true", "Optimizer/Slam2D": "true",
            "RGBD/NeighborLinkRefining": "true", "RGBD/ProximityBySpace": "true", "RGBD/ProximityPathMaxNeighbors": "10",
            "RGBD/LinearUpdate": "0.10", "RGBD/AngularUpdate": "0.10", "Rtabmap/DetectionRate": "2.0",
            "Vis/MaxDepth": "3.0", "Vis/MaxFeatures": "600",
            "Grid/Sensor": "2" if (lidar and stereo) else ("0" if lidar else "1"),
            "Grid/CellSize": "0.05", "Grid/RangeMax": "3.0", "Grid/MaxGroundAngle": "35.0", "Grid/MinClusterSize": "5",
            "Mem/IncrementalMemory": "true",
        }
        rtab.update(sim)
        out.append(Node(package="rtabmap_slam", executable="rtabmap", name="rtabmap", output="screen",
                        parameters=[rtab], arguments=["--delete_db_on_start"],
                        remappings=[("left/image_rect", "/cam0/image_rect_color"),
                                    ("right/image_rect", "/cam1/image_rect_color"),
                                    ("left/camera_info", "/cam0/camera_info"),
                                    ("right/camera_info", "/cam1/camera_info"),
                                    ("scan", "/scan_filtered"),
                                    ("odom", "/cmd_odom" if mock else "/odometry/local"),
                                    ("map", "/map"), ("localization_pose", "/localization_pose")]))
    else:
        out.append(LogInfo(msg="RTAB-Map not started (use_lidar:=false, use_stereo:=false): pose = EKF only"))

    # 6. craters (crater_map /perception/craters, Damien's map frame, z = radius) -> PointCloud2 for Nav2
    out.append(Node(package="cac_slam_bringup", executable="crater_costmap_bridge", name="crater_costmap_bridge",
                    output="screen", parameters=[sim, {"default_crater_radius": 0.25, "obstacle_height": 0.25}]))

    # 7. mock sensors (offline test): her topic names mapped onto the real ones
    if mock:
        out.append(Node(package="cac_slam_bringup", executable="mock_rover_sensors", name="mock_rover_sensors",
                        output="screen", parameters=[sim],
                        remappings=[("/vio/odom", "/cmd_odom"), ("/imu/raw", "/imu/data"),
                                    ("/stereo/left/image_rect_color", "/cam0/image_rect_color"),
                                    ("/stereo/right/image_rect_color", "/cam1/image_rect_color"),
                                    ("/stereo/left/camera_info", "/cam0/camera_info"),
                                    ("/stereo/right/camera_info", "/cam1/camera_info")]))
    return out


def generate_launch_description():
    args = [
        ("use_sim_time", "false", "use /clock (rosbag replay)"),
        ("use_mock_sensors", "false", "offline test with mock_rover_sensors"),
        ("use_lidar", "false", "YDLidar mounted and its driver running (/scan, frame laser_frame)"),
        ("use_stereo", "false", "stereo into RTAB-Map: ONLY after the stereo pair is recalibrated"),
        ("start_x", "1.0", "rover centre at start, ARENA metres (origin top-left)"),
        ("start_y", "1.0", "rover centre at start, ARENA metres (Y down)"),
        ("start_heading_deg", "0.0", "camera-end direction at start: 0 = +X, 90 = +Y (down the rule-book picture)"),
        ("base_z", "0.15", "base_footprint -> base_link height (MEASURE)"),
        ("cam_x", "0.85", "camera from the rover centre along x (1.7 m rover, camera at the camera-end tip)"),
        ("cam_y", "0.0", "camera sideways (0.375 m from the side of a 0.75 m rover = centred)"),
        ("cam_z", "0.35", "camera above base_link: 0.5 m lens height - base_z (MEASURE)"),
        ("cam_pitch_deg", "0.0", "camera tilt, + = down (MEASURE)"),
        ("cam_yaw_deg", "0.0", "0 = camera looks out of the camera end"),
    ]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
                             + [OpaqueFunction(function=setup)])
