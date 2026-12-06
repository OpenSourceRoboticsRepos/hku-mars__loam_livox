#!/bin/bash
# Headless loam_livox demo: roscore (private port) -> rosbag_loop_simple.launch rviz:=false -> recorder
# -> rosbag play -> summary (scans, per-scan time, map size, start/end gap, loop closures).
# Env: BAG (/data/loop_simple.bag), LAUNCH (rosbag_loop_simple.launch), OUT (/data/out),
#      PLAY_RATE (0.5; at 1.0 loop closure was not triggered in our runs), MAX_SEC (0 = whole bag), ROS_MASTER_URI (http://localhost:11462)
set -u
BAG=${BAG:-/data/loop_simple.bag}; LAUNCH=${LAUNCH:-rosbag_loop_simple.launch}; OUT=${OUT:-/data/out}
PLAY_RATE=${PLAY_RATE:-0.5}; MAX_SEC=${MAX_SEC:-0}
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11462}
PORT=${ROS_MASTER_URI##*:}
source /catkin_ws/devel/setup.bash
D=/catkin_ws/src/loam_livox/docker
export HOME=$OUT/home; rm -rf "$OUT"; mkdir -p "$HOME"

[ -s "$BAG" ] || "$D/fetch_bag.sh" "$(dirname "$BAG")" || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
echo "[demo] bag: $BAG"; rosbag info "$BAG" | grep -E "duration|messages|livox" | head -n 6

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
# wall time on purpose (as upstream README): scanRegistration stamps sub-frames with ros::Time::now(); under a
# 100 Hz sim /clock several sub-frames share a stamp and laserMapping reuses a freed Data_pair -> SIGSEGV
rosparam set use_sim_time false

roslaunch --wait loam_livox "$LAUNCH" rviz:=false > "$OUT/loam_livox.log" 2>&1 &
LPID=$!
python3 "$D/recorder.py" "$OUT" > "$OUT/recorder.log" 2>&1 &
RPID=$!
sleep 6

DUR=""; [ "$MAX_SEC" != "0" ] && DUR="-u $MAX_SEC"
echo "[demo] rosbag play -r $PLAY_RATE $DUR ($LAUNCH)"
T0=$(date +%s)
rosbag play -q -r "$PLAY_RATE" $DUR "$BAG" --topics /livox/lidar
sleep 10
echo "[demo] playback finished in $(( $(date +%s) - T0 )) s"
kill -INT $RPID; wait $RPID 2>/dev/null
kill -INT $LPID 2>/dev/null; wait $LPID 2>/dev/null
cat "$OUT/recorder.log"
kill -INT %1 2>/dev/null; sleep 1

python3 - "$OUT" <<'PY'
import sys, re, glob, numpy as np
out = sys.argv[1]
log = open(out + '/loam_livox.log', errors='ignore').read()
tl = glob.glob(out + '/home/Loam_livox/*timer*')
ft = [float(x) for f in tl for x in re.findall(r'Frame process cost time = ([0-9.]+) ms', open(f, errors='ignore').read())]
if ft:
    ft = np.array(ft)
    print('[demo] mapping per-scan time (Frame process): n=%d mean=%.1f ms median=%.1f ms p95=%.1f ms max=%.1f ms'
          % (len(ft), ft.mean(), np.median(ft), np.percentile(ft, 95), ft.max()))
cells_c = re.findall(r'm_pt_cell_map_corners.size\(\) = (\d+)', log)
cells_p = re.findall(r'm_pt_cell_map_planes.size\(\) = (\d+)', log)
if cells_c: print('[demo] map cells at end: corners=%s planes=%s' % (cells_c[-1], cells_p[-1]))
ll = ''.join(open(f, errors='ignore').read() for f in glob.glob(out + '/home/Loam_livox/log_loop_closure.log'))
loops = ll.count('I believe this is true loop')
cand = ll.count('ICP inlier threshold')
kf = ll.count('Current_idx')
print('[demo] keyframes: %d' % kf)
print('[demo] loop closure: %d candidate alignments checked, %d accepted ("I believe this is true loop")' % (cand, loops))
def gap(fn, name):
    try: a = np.loadtxt(fn)
    except Exception: return None
    if a.ndim != 2 or len(a) < 2: return None
    p = a[:, 1:4]; L = np.linalg.norm(np.diff(p, axis=0), axis=1).sum(); g = np.linalg.norm(p[-1] - p[0])
    print('[demo] %s: %d poses, path length %.1f m, start-end gap %.3f m (%.3f %% of length), z-gap %.3f m'
          % (name, len(a), L, g, 100 * g / max(L, 1e-9), p[-1, 2] - p[0, 2]))
    return len(a), L, g
r = gap(out + '/odom_tum.txt', 'odometry (/aft_mapped_to_init)')
gap(out + '/loop_path_tum.txt', 'after loop closure (/aft_loopclosure_path)')
open(out + '/summary.txt', 'w').write('%s %d\n' % ('none' if r is None else '%d %.2f %.3f' % r, loops))
PY
read N L G LOOPS < <(cat "$OUT/summary.txt" | awk '{print $1, $2, $3, $4}')
# path > 50 m guards against odometry stuck at the origin (seen before the m_last_maximum_time_stamp init fix).
if [ "$N" != "none" ] && [ "${N:-0}" -gt 100 ] && python3 -c "import sys; sys.exit(0 if float('$L') > 50 else 1)"; then
  echo "[demo] RESULT: PASS ($N mapped scans, path ${L} m, odometry start-end gap ${G} m, ${LOOPS} loop closures)"
else
  echo "[demo] RESULT: FAIL (no/too few mapped poses or path stuck at origin (${L:-0} m); rerun; see $OUT/loam_livox.log)"; exit 1
fi
