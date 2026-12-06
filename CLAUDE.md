# CLAUDE.md

## What this is
loam_livox (ICRA 2020, "Loam livox: A fast, robust, high-precision LiDAR odometry and mapping package for
LiDARs of small FoV", HKU MARS lab). ROS 1 catkin package: LOAM-style LiDAR odometry and mapping tuned for
Livox (non-repetitive, small-FoV) LiDARs, plus point-cloud-based loop closure (second paper, arXiv 1909.11811).
No IMU, no deep learning.

## Build
Ubuntu 16.04/18.04 + ROS Kinetic/Melodic upstream; works on Noetic (Ubuntu 20.04) with two OpenCV-4 fixes
(`opencv/cv.h` -> `opencv2/opencv.hpp`, `CV_CAP_PROP_*` -> `cv::CAP_PROP_*`). Deps: PCL (>= 1.9 recommended),
Ceres, Eigen, OpenCV, tf, cv_bridge, image_transport. `catkin_make` in a workspace.

## Run
- Live: `roslaunch loam_livox livox.launch` then the livox_ros_driver (publishes `/livox/lidar`, sensor_msgs/PointCloud2).
- Bags (Google Drive links in README): `roslaunch loam_livox rosbag.launch` / `rosbag_largescale.launch` /
  `rosbag_mid100.launch` / `rosbag_loop_simple.launch` / `rosbag_loop.launch`, then `rosbag play <bag>`.
  All launch files take `rviz:=false` for headless use.
- Outputs log files (`log_timer.log`, ...) to `$HOME/Loam_livox` (common/log_save_dir).

## Architecture
- `source/laser_feature_extractor.cpp` (`livox_scanRegistration`): subscribes `/laser_points_0` (remapped to
  `/livox/lidar`), splits Livox scan into pseudo-lines (`livox_feature_extractor.hpp`), computes curvature,
  rejects bad points, publishes `/pc2_corners`, `/pc2_surface`, `/pc2_full`.
- `source/laser_mapping.cpp` (`livox_laserMapping`, `laser_mapping.hpp`): scan-to-map registration with Ceres
  (`point_cloud_registration.hpp`, `ceres_icp.hpp`), cell-based map (`cell_map_keyframe.hpp`), motion deblur,
  keyframes + loop detection (`scene_alignment.hpp`) and pose-graph optimisation (`ceres_pose_graph_3d.hpp`).
  Publishes `/aft_mapped_to_init` (odometry), `/aft_mapped_path`, `/aft_loopclosure_path`, `/laser_cloud_surround`.
- `config/performance_{precision,realtime}.yaml`: parameters loaded by the launch files.
- `include/tools/`: logger, timer, PCL helpers, rapidjson.

## Docker (replication)
- `Dockerfile`: `ros:noetic-ros-base-focal`, apt PCL 1.10 / Ceres 1.14 / OpenCV 4, patches (image copy only) the
  OpenCV-4 includes and the uninitialised `Livox_laser::m_last_maximum_time_stamp` (otherwise the per-point time
  tags are sometimes garbage and the odometry stays at the origin), `catkin_make`. CPU only.
- Play bags in wall time (no `use_sim_time`/`--clock`): scanRegistration stamps sub-frames with `ros::Time::now()`;
  under a sim clock several share a stamp and laserMapping reuses a freed `Data_pair` (SIGSEGV).
- `docker/fetch_bag.sh`: downloads README sample `loop_simple.bag` (Google Drive, via gdown).
- `docker/run_demo.sh` (default CMD): private roscore (port 11462), `rosbag_loop_simple.launch rviz:=false`,
  `docker/recorder.py` (odometry/loop path/map size), `rosbag play -r 0.5` (at 1.0x no loop was accepted), then summary and `[demo] RESULT: PASS|FAIL`.
```
docker build --progress=plain -t osrr/hku-mars__loam_livox:demo .
docker run --rm --name osrr_loamlivox -v $PWD/data:/data osrr/hku-mars__loam_livox:demo
```
