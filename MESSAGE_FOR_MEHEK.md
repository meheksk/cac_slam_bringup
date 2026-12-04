Hi Mehek, your cac_slam_bringup (branch `mehek`, commit ade4ef3) was reviewed and set up for the real rover and
Damien's arena map. The design is good and kept (global EKF owns map->odom, RTAB-Map 2D with publish_tf off feeding the
EKF, wall filter, crater costmap bridge, mock sensors). Your three Python nodes are NOT changed.
Fixed package: `final/7_crater_map/for_mehek/cac_slam_bringup` on the Jetson (details in REVIEW.md next to it).
Please copy it over `src/cac_slam_bringup` on your branch.

WHAT WAS CHANGED
1. config/arena_scan_filter.yaml ADDED - the launch loaded it but it was missing, so the launch failed.
2. No VIO exists (dropped from the plan) -> both EKFs now use /cmd_odom (rover_link bridge, vx vy vyaw) + /imu/data
   (gyro yaw rate) instead of /vio/odom.
3. config/ekf_local.yaml ADDED - nothing on the rover published odom->base_footprint (the bridge gives /cmd_odom as a
   topic only, no TF); the local EKF now owns that TF and publishes /odometry/local.
4. Madgwick REMOVED - it would publish /imu/data on top of the bridge's /imu/data, no magnetometer is allowed so its yaw
   drifts anyway; the EKFs use the gyro rate directly.
5. Frame names fixed to the real rover: laser_frame (YDLidar driver), imu (bridge), and the missing camera chain
   base_link -> stereo_camera_link -> cam0_optical_frame -> cam1_optical_frame.
6. Camera TF = real mount: camera on the bot at (0, 0.375, 0.4-0.6 m) from the camera-end corner
   -> base_link (0.85, 0, 0.35) with base_footprint->base_link 0.15. Pitch 0 until measured.
7. Start pose: launch args start_x, start_y, start_heading_deg in ARENA numbers (origin top-left, Y down, heading of
   the camera end, 0 = +X) -> EKF initial_state in the map frame with Damien's rule map_y = 5 - arena_y,
   map_yaw = -heading. Live reset: RViz "2D Pose Estimate" (/initialpose).
8. RTAB-Map only starts with use_lidar:=true and/or use_stereo:=true. Stereo stays OFF until the stereo pair is
   recalibrated (current camera_info is degenerate: fx = -417, only 0.1 % of image_rect is real image).
   Inputs remapped to /cam0/image_rect_color, /cam1/..., /scan_filtered, odom /odometry/local.
9. Mock mode remaps your mock topics (/vio/odom, /imu/raw, /stereo/...) onto the real names, adds lidar_link/imu_link
   TFs, and does not start the local EKF (the mock publishes odom->base_footprint itself).
10. package.xml: robot_localization added, madgwick/laser_filters removed, rtabmap_slam as exec_depend.
11. config/arena.yaml ADDED = Damien's final arena map (branch damien). Your map frame already matches it.
12. The package exists twice on your branch (repo root and src/): keep only src/cac_slam_bringup (colcon refuses
    duplicate package names).

TESTED ON THE JETSON (no hardware): mock mode -> /odometry/global 20 Hz, /scan_filtered 10 Hz, full TF chain
map -> ... -> cam0_optical_frame, craters on /perception/craters -> /perception/craters_cloud (24 points each).
Real mode with bridge stand-ins -> local EKF gives odom->base_footprint, /odometry/global starts at map (1.0, 4.0)
for arena start (1.0, 1.0). No errors. NOT yet tested: RTAB-Map itself (being installed), real lidar, real bridge.

HOW CRATERS REACH YOU
crater_map (final/7_crater_map) publishes /perception/craters: PoseArray in Damien's `map` frame, x/y metres, z =
crater radius 0.25 -> exactly what your crater_costmap_bridge reads. With your SLAM running, crater_map takes the rover
pose from /odometry/global (pose_frame: global), so both use the same map.

STILL TO DO (you)
1. Measure and set in the launch args: base_z, cam_z, cam_pitch_deg, lidar and IMU position (+ IMU mount rotation:
   the bridge gives raw sensor axes).
2. Drive test for /cmd_odom distance error (EKF covariances; bridge placeholders are 10 % and 3 deg/m).
3. Lidar: mount it, run rover_lidar (frame laser_frame), then use_lidar:=true.
4. Optional: starting-zone ArUco node publishing /aruco/pose in the map frame (marker positions in Damien's
   arena.yaml still to be measured). The global EKF already listens for it.
5. Stereo into RTAB-Map only after recalibration.
6. Rover length: Damien's arena.yaml says 1.5 m, the team says 1.7 m - confirm (changes cam_x: 0.75 vs 0.85).

RUN
  ros2 launch cac_slam_bringup cac_slam_bringup.launch.py start_x:=1.0 start_y:=1.0 start_heading_deg:=0
  ros2 launch cac_slam_bringup cac_slam_bringup.launch.py use_mock_sensors:=true     (offline test)
  Start pose from a tape: python3 tools/set_start_pose.py --front X Y --rear X Y  (in final/7_crater_map) prints the
  launch line.
