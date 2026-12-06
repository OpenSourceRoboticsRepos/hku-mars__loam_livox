# loam_livox (ICRA 2020) - LiDAR odometry and mapping (+ loop closure) for small-FoV Livox LiDARs.
# ROS 1 Noetic (Ubuntu 20.04; PCL 1.10 as the README recommends >= 1.9, Ceres 1.14 from apt), CPU only,
# headless (launch files are started with rviz:=false). The package only consumes sensor_msgs/PointCloud2
# (/livox/lidar), so no livox_ros_driver is needed.
#
# Build:
#   docker build --progress=plain -t osrr/hku-mars__loam_livox:demo .
#
# Data: README sample bag "loop_simple.bag" (Google Drive id 1rXRzbiZYeFtCWhmwCj8OuZaUUkGCsNrM, Livox Mid-40,
# a closed loop around a building at HKU). Fetch it into ./data (the demo also fetches it if missing):
#   mkdir -p data && docker run --rm -v $PWD/data:/data osrr/hku-mars__loam_livox:demo /catkin_ws/src/loam_livox/docker/fetch_bag.sh /data
#
# Demo (roscore on a private port -> launch/rosbag_loop_simple.launch rviz:=false (scanRegistration +
# laserMapping with loop closure) -> odometry/path recorder -> rosbag play -> summary: scans mapped,
# per-scan mapping time (log_timer.log), map cells/points, start-end gap of the odometry and of the
# loop-closure-corrected path, loop closures detected; prints "[demo] RESULT: PASS|FAIL"; ~3 min at 0.5x):
#   docker run --rm --name osrr_loamlivox -v $PWD/data:/data osrr/hku-mars__loam_livox:demo
#
# Knobs (env): BAG (default /data/loop_simple.bag), LAUNCH (default rosbag_loop_simple.launch),
# PLAY_RATE (default 0.5; at 1.0 no loop was accepted in our runs), MAX_SEC (bag seconds to play, 0 = all), ROS_MASTER_URI (default http://localhost:11462).

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates python3-pip python3-numpy \
        libeigen3-dev libpcl-dev libopencv-dev libceres-dev libgoogle-glog-dev \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-tf \
        ros-noetic-image-transport ros-noetic-message-filters ros-noetic-rosbag ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir gdown==5.2.0

COPY . /catkin_ws/src/loam_livox
# (in the image only) OpenCV 4 dropped the legacy C header opencv/cv.h and the CV_CAP_PROP_* constants
# (read_camera is a webcam utility unrelated to the method; it is patched so the package builds unchanged otherwise).
# Upstream bug: Livox_laser::m_last_maximum_time_stamp is never initialised; extract_laser_features() compares the
# first scan time against it, so with garbage memory all per-point time tags (stored in intensity) become garbage,
# laserMapping rejects every pose update ("older update") and the odometry stays at the origin (2 of 6 runs here).
RUN cd /catkin_ws/src/loam_livox \
    && sed -i 's#<opencv/cv.h>#<opencv2/opencv.hpp>#' source/laser_feature_extractor.hpp \
    && sed -i 's/CV_CAP_PROP_SETTINGS/cv::CAP_PROP_SETTINGS/; s/CV_CAP_PROP_FRAME_/cv::CAP_PROP_FRAME_/g' source/read_camera.cpp \
    && sed -i 's/^\(\s*double m_last_maximum_time_stamp\);/\1 = 0.0;/' source/livox_feature_extractor.hpp \
    && grep -q "m_last_maximum_time_stamp = 0.0;" source/livox_feature_extractor.hpp \
    && touch docker/CATKIN_IGNORE

RUN source /opt/ros/noetic/setup.bash && cd /catkin_ws \
    && (catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" > /tmp/catkin.log 2>&1; grep -v "^\[ *[0-9]*%\]" /tmp/catkin.log | grep -v "warning\|note:\|^ *|\|^ *[0-9]* |\|~~~\|\^" | tail -n 60) \
    && test -x devel/lib/loam_livox/livox_laserMapping && test -x devel/lib/loam_livox/livox_scanRegistration

RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc
ENV ROS_MASTER_URI=http://localhost:11462
WORKDIR /catkin_ws
CMD ["/catkin_ws/src/loam_livox/docker/run_demo.sh"]
