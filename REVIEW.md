# cac_slam_bringup: review + fixed version for the real rover (2026-12-04)

Base: Mehek's branch `mehek`, commit ade4ef3 (2026-12-03 16:45), `src/cac_slam_bringup`. Her Python nodes
(`arena_scan_filter.py`, `crater_costmap_bridge.py`, `mock_rover_sensors.py`) are **unchanged**. Changed: the launch
file, `config/ekf_global.yaml`, `package.xml`. Added: `config/ekf_local.yaml`, `config/arena_scan_filter.yaml`,
`config/arena.yaml` (Damien's final arena map, copied from branch `damien`, commit 1a7fe34).

## What she has built (good, kept)
* Right architecture for this arena: global EKF owns `map -> odom`, RTAB-Map as a 2D (3-DoF) corrector with
  `publish_tf: false` feeding the EKF differentially, so a start-zone pose anchor never makes the map jump.
* `map` frame = origin bottom-left, +Y up: **identical to Damien's arena.yaml ROS map** (map_y = 5 - arena_y).
* `arena_scan_filter`: drops lidar returns on the walls (rules: walls may not be used for autonomy).
* `crater_costmap_bridge`: craters (PoseArray, z = radius) -> 24-point rings as a PointCloud2 for Nav2.
* `mock_rover_sensors`: offline test rig. Older work on the branch: landmark-SLAM S2 simulation (fake world, plots).

## Why the original would not run on the rover
| # | Problem | Fix in this version |
|---|---|---|
| 1 | Launch loads `config/arena_scan_filter.yaml`, which does not exist on the branch: the launch fails | file added (9 x 5 m, margin 0.35) |
| 2 | Inputs that nothing on the rover publishes: `/vio/odom` (VIO was dropped from the plan), `/imu/raw`, `/stereo/left/...` | EKFs use `/cmd_odom` (rover_link bridge) + `/imu/data`; camera topics `/cam0`, `/cam1` |
| 3 | Nothing publishes `odom -> base_footprint` (her design expected VIO to; the bridge publishes `/cmd_odom` as a topic only, no TF) | new **local EKF** (`/cmd_odom` vx/vy/vyaw + gyro) owns `odom -> base_footprint` |
| 4 | Madgwick reads `/imu/raw` and publishes `/imu/data`: would fight the bridge, which already publishes `/imu/data`; no magnetometer allowed, so its yaw drifts anyway; not installed | removed; EKFs use the gyro yaw rate directly |
| 5 | Frame names do not match the rover: lidar driver frame is `laser_frame` (not `lidar_link`), bridge IMU frame is `imu` (not `imu_link`), images are `cam0_optical_frame` (no TF to it existed) | static TFs use the real names, incl. `stereo_camera_link -> cam0_optical_frame -> cam1_optical_frame` |
| 6 | Camera TF was a placeholder (0.45, 0, 0.40, pitch 17 deg) | camera on the bot at (0, 0.375, 0.4-0.6 m) from the camera-end corner = (0.85, 0, 0.35) from base_link (0.5 m lens height - 0.15 base); pitch 0 until measured |
| 7 | RTAB-Map always started with stereo: the current stereo calibration gives a degenerate camera_info (fx = -417; only 0.1 % of `image_rect` is real image), and RTAB-Map is not installed on the Jetson | RTAB-Map starts only with `use_lidar:=true` and/or `use_stereo:=true` (stereo only after recalibration) |
| 8 | Start pose: arena.yaml says the start is random and must be initialised; the EKF had no initial state | launch args `start_x/start_y/start_heading_deg` in ARENA numbers -> `initial_state` in map frame; live reset with RViz "2D Pose Estimate" (`/initialpose`) |
| 9 | Package duplicated at the repo root and in `src/` with different launch files (colcon: duplicate package name) | use only `src/cac_slam_bringup` |
| 10 | `package.xml` depended on madgwick/laser_filters but not on robot_localization | fixed |

## Tested on the Jetson (2026-12-04, ROS 2 Jazzy, own ROS domain, no hardware)
Mock mode (`use_mock_sensors:=true`): `/odometry/global` 20 Hz, `/scan_filtered` 10 Hz, TF map -> odom ->
base_footprint -> base_link -> stereo_camera_link -> cam0_optical_frame complete, 2 craters on `/perception/craters`
(map frame) -> `/perception/craters_cloud` with 48 points. Real-rover mode with `/cmd_odom` + `/imu/data` stand-ins:
local EKF publishes odom -> base_footprint, `/odometry/global` starts at map (1.0, 4.0) for arena start (1.0, 1.0),
camera at map (1.85, 4.0). No errors in either launch log. **Not tested:** RTAB-Map itself (not installed), the real
lidar, the real bridge.

## Install / run
```bash
sudo apt install ros-jazzy-rtabmap-ros            # only needed for use_lidar / use_stereo
cp -r cac_slam_bringup ~/<ws>/src/ && cd ~/<ws> && colcon build --packages-select cac_slam_bringup
ros2 launch cac_slam_bringup cac_slam_bringup.launch.py start_x:=1.0 start_y:=1.0 start_heading_deg:=0
```
Start pose from a tape measure: `python3 tools/set_start_pose.py --front X Y --rear X Y` in `final/7_crater_map`
prints this launch line. Needs running alongside: the rover_link bridge (`/cmd_odom`, `/imu/data`), and for craters
the stereo/crater nodes + `crater_map` with `pose_topic: /odometry/global`, `pose_frame: global`.

## Still to do (Mehek)
1. Measure and set: `base_z`, `cam_z`, `cam_pitch_deg`, lidar and IMU positions (IMU mount rotation matters: the bridge
   gives raw sensor axes).
2. Real distance-error numbers for `/cmd_odom` (drive test) so the EKF covariances are right.
3. Lidar: mount it, run its driver (`rover_lidar`, frame `laser_frame`), then `use_lidar:=true`.
4. Starting-zone ArUco node publishing `/aruco/pose` in the map frame (Damien's arena.yaml, marker positions to be
   measured): optional, the EKF already listens for it.
5. Stereo into RTAB-Map only after the stereo pair is recalibrated.
