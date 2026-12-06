---
venue: ICRA
year: 2020
repo: hku-mars__loam_livox
url: https://github.com/hku-mars/loam_livox
commit: 10778e4
paper: "Loam livox: A fast, robust, high-precision LiDAR odometry and mapping package for LiDARs of small FoV"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/fetch_bag.sh, docker/recorder.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded README sample loop_simple.bag (Livox Mid-40, 261 MB, 81 s, 1631 scans; Google Drive via gdown)
demo: launch/rosbag_loop_simple.launch rviz:=false (scanRegistration + laserMapping with loop closure) on the whole loop_simple.bag at 0.5x; records odometry, keyframes, loop closures, per-scan mapping time, map size
run_command: docker build --progress=plain -t osrr/hku-mars__loam_livox:demo . && docker run --rm --name osrr_loamlivox -v $PWD/data:/data osrr/hku-mars__loam_livox:demo
result: partial
result_detail: "loop_simple.bag: 4834 mapped sub-frames, 45 keyframes, 1 loop closure accepted (5 candidates), mapping 16.1 ms mean / 40.6 ms p95 per frame (paper 35.7 ms single-thread i7-9700K), start-end gap of the odometry 2.6 m on a ~69 m loop; flaky: 1 of 3 default runs hung mid-bag (upstream threading bug) (reviewer: partial because the sample bag has no ground truth, so the precision claim is unchecked, and 1 of 3 default runs stalls on an upstream threading bug)"
fixes: "OpenCV 4: opencv/cv.h -> opencv2/opencv.hpp and CV_CAP_PROP_* -> cv::CAP_PROP_* (image copy only); uninitialised Livox_laser::m_last_maximum_time_stamp initialised to 0 (otherwise odometry intermittently stuck at origin); bags played in wall time without use_sim_time/--clock (sim clock makes sub-frame stamps collide -> use-after-free SIGSEGV in laserMapping); playback at 0.5x (no loop accepted at 1.0x)"
image_size: 4.41 GB
build_minutes: 7
work_minutes: 125
date: "2026-12-06"
---

## Summary

loam_livox builds on ROS 1 Noetic (Ubuntu 20.04, PCL 1.10, Ceres 1.14, OpenCV 4). It runs headless and CPU-only on
the README's loop-closure sample bag `loop_simple.bag` (Livox Mid-40, a closed loop around a building at HKU, 81 s).
The odometry reproduces the README figure: a rectangle of about 13 x 22 m (about 69 m around). The end of the
odometry is 2.6 to 3.0 m from the start; the bag itself does not end exactly at the starting point (see
`pics/loop_simple.png`). The loop detector builds 45 keyframes, checks 5 to 6 candidate alignments and accepts one
loop (keyframe at frame 4705 against frame 300). Ceres pose-graph optimisation then converges and publishes the
corrected keyframe path. Mean mapping time is 16 to 18 ms per (sub-)frame on this host (p95 41 to 43 ms). The
paper reports 35.7 ms per frame single-threaded on an i7-9700K, so the timing is in line.
Three upstream bugs, all latent, show up on this toolchain:
- an uninitialised member that sometimes leaves the odometry stuck at the origin (fixed in the image);
- a use-after-free under sim time (avoided by playing the bag in wall time, which is what the README does);
- a concurrency liveness bug: laserMapping sometimes stops producing poses in the middle of the bag (not fixed).

## Repository

- Single catkin package with two nodes. `livox_scanRegistration` (`source/laser_feature_extractor.cpp`,
  `livox_feature_extractor.hpp`) splits each Livox scan into 3 time pieces (odom_mode 1), extracts corner and plane
  features, and encodes per-point time in the intensity field. `livox_laserMapping` (`source/laser_mapping.cpp/.hpp`)
  does scan-to-map Ceres ICP, keeps a cell map, and runs keyframes, loop detection and pose-graph optimisation
  (second paper, arXiv 1909.11811). A webcam utility `read_camera` is also included.
- Input is plain `sensor_msgs/PointCloud2` on `/livox/lidar`, so no livox_ros_driver stand-in was needed (unlike FAST-LIVO).
- Data: Google Drive links in the README. `loop_simple.bag` (id 1rXRzbiZYeFtCWhmwCj8OuZaUUkGCsNrM) is the smallest
  and is the authors' loop-closure demo. gdown downloaded it at about 0.5 MB/s (about 9 min).
- No ground truth is provided for these bags.

## Steps

1. Read the README, CMakeLists and launch files. All launch files have `<arg name="rviz" default="true"/>`, so
   `rviz:=false` gives a headless run with the upstream launch file unchanged.
2. Dockerfile: `ros:noetic-ros-base-focal`, apt `libpcl-dev libceres-dev libopencv-dev` plus ROS tf, cv_bridge,
   image_transport and pcl_ros. Two OpenCV-4 rots were fixed with sed in the image copy: `#include <opencv/cv.h>` in
   `laser_feature_extractor.hpp`, and `CV_CAP_PROP_*` in `read_camera.cpp`. catkin_make then built cleanly (warnings
   only), in about 1 min (about 6 min for apt).
3. First run (with `use_sim_time` + `rosbag play --clock`, as in the FAST-LIVO demo): laserMapping died at once,
   `process has died [exit code -11]`. A gdb backtrace showed SIGSEGV in `pcl::fromROSMsg` → `std::string::_M_assign`
   inside the main loop of `Laser_mapping`. Cause: scanRegistration stamps each of the 3 sub-frames with
   `ros::Time::now()`. Under a 100 Hz sim clock several sub-frames share a stamp. laserMapping groups messages by
   stamp in `m_map_data_pair` and deletes each `Data_pair` after use without erasing it from the map, so a repeated
   stamp reuses freed memory. Fix: play in wall time, as the README does (`rosbag play` without `--clock`).
4. Second run: no crash, but `/aft_mapped_to_init` stayed at exactly (0,0,0) for all 522 frames. `log_mapping.log`
   showed `New added regtime 10000` and then `***** older update, reject update pose *****` for every frame. A short
   15 s rerun worked (20 m of path), so the failure was intermittent. With `fprintf` instrumentation in a throwaway
   container I reproduced it in 1 of 3 short tries: the point time tags (intensity) were garbage
   (`min_t=10000 max_t=6.8e25`). Root cause: `Livox_laser::m_last_maximum_time_stamp` is never initialised, and
   `extract_laser_features()` compares the first scan's time against it. Fix in the image:
   `double m_last_maximum_time_stamp = 0.0;`. After the fix, 10 of 10 short restart tries started correctly.
5. Full bag at 1.0x: 4274 poses, 41 keyframes, mapping 20 ms mean, but 0 loop candidates. At 0.5x: 45 keyframes,
   6 candidates, 1 loop accepted. 0.5x became the demo default.
6. Final runs at 0.5x with all fixes: 2 PASS (runs 7 and 9, below). One run (run 8) stopped producing poses after
   1168 frames: the laserMapping main loop stopped at bag time 65 s, with no crash, and that stretch had 788
   `Reject update` registrations. This looks like the `if_matchbuff_and_pc_sync()` wait-loop / thread-pool
   liveness problem in `laser_mapping.hpp`. Other suspicious code there: `process_new_scan()` locks
   `m_mutex_buff_for_matching_corner` but unlocks `..._surface`, and the reverse. I did not fix this (time box). The
   demo's PASS check (more than 100 poses and path over 50 m) catches it and prints FAIL with a "rerun" hint.

## Result

Default command, run 9 (run 7 is similar: 4836 sub-frames, 17.7 ms mean, 6 candidates, 1 loop, gap 2.97 m):
```
[demo] bag: /data/loop_simple.bag
duration:    1:21s (81s)
topics:      /livox/lidar   1631 msgs    : sensor_msgs/PointCloud2
[demo] rosbag play -r 0.5  (rosbag_loop_simple.launch)
[demo] playback finished in 174 s
odom_msgs 4834
loop_path_msgs 1 loop_path_poses 45
surround_pts_last 93728
[demo] mapping per-scan time (Frame process): n=4833 mean=16.1 ms median=12.8 ms p95=40.6 ms max=88.2 ms
[demo] keyframes: 45
[demo] loop closure: 5 candidate alignments checked, 1 accepted ("I believe this is true loop")
[demo] odometry (/aft_mapped_to_init): 4834 poses, path length 174.1 m, start-end gap 2.605 m (1.496 % of length), z-gap 0.490 m
[demo] after loop closure (/aft_loopclosure_path): 45 poses, path length 69.0 m, start-end gap 3.743 m (5.424 % of length), z-gap -0.047 m
[demo] RESULT: PASS (4834 mapped scans, path 174.14 m, odometry start-end gap 2.605 m, 1 loop closures)
```
From `log_loop_closure.log`: `pose_4705.json -- pose_300.json, ICP inlier threshold = 0.000000, 0.199439 ...
I believe this is true loop.` Pose graph: `Ceres Solver Report: Iterations: 7, Initial cost: 1.23e+00, Final cost:
9.3e-04, Termination: CONVERGENCE`.

Comparison with the paper:
- Per-frame time: paper Table I gives 35.68 ms per frame single-thread on an i7-9700K (17.24 ms with 3 threads)
  and 54.6 ms on a DJI Manifold 2. Here it is 16 to 18 ms mean per sub-frame with `maximum_parallel_thread: 1`,
  roughly 50 sub-frames/s of input. Real time with margin.
- Drift: the paper gives 0.41% / 0.65% distance error against GPS and Google Maps on its own datasets. No ground
  truth comes with this bag. The odometry "path length" (174 m) is inflated by sub-frame pose jitter at about 60 Hz.
  The real loop is about 69 m (keyframe path). The end-to-start gap of 2.6 to 3.0 m is an upper bound on drift
  (about 4% of 69 m), because the recording does not end exactly at the start point.
- Loop closure: detected and optimised as in the authors' README figure. The start-end gap of the keyframe path
  (3.7 m) is not a drift measure: it is keyframe-start poses, from frame 300 to 4705.
- Map size: the last `/laser_cloud_surround` has about 93k points (0.3 m resolution). 45 keyframes of about
  1000 to 2800 cells each.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__loam_livox.git
cd hku-mars__loam_livox
docker build --progress=plain -t osrr/hku-mars__loam_livox:demo .
mkdir -p data   # loop_simple.bag is downloaded here on first run (gdown, 261 MB)
docker run --rm --name osrr_loamlivox -v $PWD/data:/data osrr/hku-mars__loam_livox:demo
# knobs: -e PLAY_RATE=1.0  -e MAX_SEC=30  -e BAG=/data/other.bag -e LAUNCH=rosbag.launch -e OUT=/data/out2
```
Outputs go to `data/out/`: `loam_livox.log`, `odom_tum.txt`, `loop_path_tum.txt`, and `home/Loam_livox/` (`log_timer.log`,
`log_loop_closure.log`, `loop.g2o`, ...). The bag used here is in `/data/ecervera/replication_scratch/hku-mars__loam_livox/data/`.
The ROS master is on private port 11462 (ROS 1, no ROS_DOMAIN_ID).

## Limitations / notes

- **Reviewer note (result changed from success to partial):** speed matches the paper and loop closure works, but accuracy (the paper's high-precision claim) cannot be checked on the public sample bag (no ground truth; only an upper bound on loop drift), and the demo is flaky (1 of 3 runs stalls mid-bag on an upstream threading bug).

- Flaky: in 3 default (0.5x) runs after the fixes, 2 passed and 1 hung mid-bag. The cause is upstream
  multi-threading in laserMapping (sync wait loop / crossed mutex lock-unlock); it is not fixed. Rerun on FAIL.
  At 1.0x the mapping ran through, but no loop was accepted in that run.
- Results are timing-dependent: wall-clock playback, asynchronous threads, and up to 2 s of frames rejected as
  "older update". Numbers vary run to run (keyframes 41 to 45, gap 2.6 to 3.6 m).
- No ground truth, so drift is measured only as the end-start gap of a nearly closed loop.
- Only the small loop sample was run. The large-scale HKUST and Mid-100 bags were not tried.
- CPU only. No GPU is involved in this package.
