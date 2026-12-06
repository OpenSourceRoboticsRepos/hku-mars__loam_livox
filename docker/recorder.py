#!/usr/bin/env python3
"""Record loam_livox outputs headlessly: mapped odometry (TUM), last loop-closure path, last surround-map size."""
import sys, rospy
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2

out = sys.argv[1]
odom = []
state = {'loop_path': None, 'n_loop_path_msgs': 0, 'surround_pts': 0, 'map_pts': 0}

def on_odom(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    odom.append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

def on_loop(m):
    state['loop_path'] = m; state['n_loop_path_msgs'] += 1

def on_surround(m):
    state['surround_pts'] = m.width * m.height

def on_map(m):
    state['map_pts'] = max(state['map_pts'], m.width * m.height)

rospy.init_node('loam_livox_recorder')
rospy.Subscriber('/aft_mapped_to_init', Odometry, on_odom, queue_size=10000)
rospy.Subscriber('/aft_loopclosure_path', Path, on_loop, queue_size=10)
rospy.Subscriber('/laser_cloud_surround', PointCloud2, on_surround, queue_size=2)
rospy.Subscriber('/laser_cloud_map', PointCloud2, on_map, queue_size=2)
rospy.spin()

with open(out + '/odom_tum.txt', 'w') as f:
    for r in odom: f.write('%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n' % r)
lp = state['loop_path']
if lp is not None:
    with open(out + '/loop_path_tum.txt', 'w') as f:
        for ps in lp.poses:
            p, q = ps.pose.position, ps.pose.orientation
            f.write('%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n' % (ps.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
print('odom_msgs %d' % len(odom))
print('loop_path_msgs %d loop_path_poses %d' % (state['n_loop_path_msgs'], 0 if lp is None else len(lp.poses)))
print('surround_pts_last %d' % state['surround_pts'])
print('map_pts_max %d' % state['map_pts'])
