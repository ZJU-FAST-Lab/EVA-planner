#!/usr/bin/env python3
"""Headless evaluator for one EVA-Planner flight across the random forest.

Waits for the simulated quadrotor, the ground-truth map and the planner, sends
the goal on /goal (what rviz's "3D Nav Goal" does in the README's example) and
samples the odometry at 50 Hz until the quadrotor is within GOAL_TOL of the goal
or the timeout expires. It reports the flight time (the quantity of the paper's
Table II), path length, mean and maximum speed, the minimum distance to the
ground-truth obstacle cloud, and the mean speed close to (< NEAR m) and far from
(> FAR m) obstacles, which shows the environment-adaptive behaviour (slower near
obstacles, faster in free space). A flight counts as a success when the goal is
reached and the quadrotor never comes closer than OBS_COLLISION m to an obstacle
point.

One ``[demo] TRIAL ...`` line is printed and the numbers are written as JSON to
``$DEMO_OUT_DIR`` (or a temporary directory).
"""
import json
import os
import tempfile

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

GOAL_TOL = 1.0
MOVE_TOL = 0.2
OBS_COLLISION = 0.1   # m between quadrotor centre and an obstacle voxel centre
NEAR = 1.0            # m: "close to obstacles"
FAR = 2.0             # m: "free space"


class Monitor:
    def __init__(self):
        self.pos = None
        self.vel = None
        self.tree = None
        self.map_seen = False
        rospy.Subscriber('/visual_slam/odom', Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber('/map_generator/global_cloud', PointCloud2, self.map_cb,
                         queue_size=1)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos = np.array([p.x, p.y, p.z])
        self.vel = np.array([v.x, v.y, v.z])

    def map_cb(self, msg):
        if self.map_seen:
            return
        pts = np.array([q[:3] for q in point_cloud2.read_points(msg, skip_nans=True)])
        self.tree = cKDTree(pts) if len(pts) else None
        self.map_seen = True


def planner_listening():
    """True once the planner subscribes to the waypoint generator's output."""
    try:
        _, subs, _ = rosgraph.Master('/flight_monitor').getSystemState()
    except (OSError, rosgraph.MasterError):
        return False
    return any(t == '/waypoint_generator/waypoints' and n for t, n in subs)


def main():
    rospy.init_node('flight_monitor', anonymous=True)
    label = rospy.get_param('~label', 'trial')
    timeout = float(rospy.get_param('~timeout', 120.0))
    goal = np.array([float(rospy.get_param('~goal_x', 19.0)),
                     float(rospy.get_param('~goal_y', 0.0)), 1.0])
    goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)
    mon = Monitor()

    deadline = rospy.Time.now() + rospy.Duration(120.0)
    while not rospy.is_shutdown() and (mon.pos is None or not mon.map_seen
                                       or not planner_listening()
                                       or goal_pub.get_num_connections() == 0):
        if rospy.Time.now() > deadline:
            print('[demo] TRIAL %s ERROR: no odometry/map/planner after 120 s' % label,
                  flush=True)
            return
        rospy.sleep(0.2)
    rospy.sleep(5.0)  # let the local map fill from the first sensor scans (rviz users click later)
    n_obs = 0 if mon.tree is None else mon.tree.n
    print('[demo] %s: map with %d obstacle points, quadrotor at (%.1f, %.1f), goal (%.1f, %.1f)'
          % (label, n_obs, mon.pos[0], mon.pos[1], goal[0], goal[1]), flush=True)

    msg = PoseStamped()
    msg.header.frame_id = 'world'
    msg.header.stamp = rospy.Time.now()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
    msg.pose.orientation.w = 1.0
    goal_pub.publish(msg)

    rate = rospy.Rate(50)
    t0 = rospy.Time.now()
    start = mon.pos.copy()
    last = start.copy()
    dist = 0.0
    t_dep = t_arr = None
    clear_min = np.inf
    samples = []  # (speed, clearance) while flying
    track = []    # (t, x, y, z, speed) at 5 Hz, kept in the JSON
    while not rospy.is_shutdown():
        now = (rospy.Time.now() - t0).to_sec()
        cur = mon.pos.copy()
        speed = float(np.linalg.norm(mon.vel))
        dist += float(np.linalg.norm(cur - last))
        last = cur
        clear = float(mon.tree.query(cur)[0]) if mon.tree is not None else np.inf
        clear_min = min(clear_min, clear)
        if t_dep is None and np.linalg.norm(cur[:2] - start[:2]) > MOVE_TOL:
            t_dep = now
        if t_dep is not None:
            samples.append((speed, clear))
        if len(track) <= now * 5:
            track.append([round(now, 2)] + [round(float(c), 3) for c in cur] + [round(speed, 3)])
        if np.linalg.norm(cur - goal) < GOAL_TOL:
            t_arr = now
            break
        if now > timeout:
            break
        rate.sleep()

    sp = np.array(samples) if samples else np.zeros((0, 2))

    def mean_speed(mask):
        return float(sp[mask, 0].mean()) if mask.any() else None
    near = mean_speed(sp[:, 1] < NEAR)
    far = mean_speed(sp[:, 1] > FAR)
    reached = t_arr is not None
    flight_time = (t_arr - t_dep) if reached and t_dep is not None else None
    success = reached and clear_min > OBS_COLLISION
    res = {'label': label, 'success': bool(success), 'reached': bool(reached),
           'obstacle_points': int(n_obs), 'flight_time': flight_time,
           'time_from_goal': t_arr, 'path_length': dist,
           'mean_speed': dist / flight_time if flight_time else None,
           'max_speed': float(sp[:, 0].max()) if len(sp) else None,
           'min_clearance': None if np.isinf(clear_min) else clear_min,
           'speed_near': near, 'speed_far': far, 'track': track}

    def fmt(v, f):
        return 'n/a' if v is None else f % v
    print('[demo] TRIAL %s success=%s reached=%s flight_time=%s path=%.1f m mean_speed=%s '
          'max_speed=%s min_clearance=%s speed(<%.0fm)=%s speed(>%.0fm)=%s' % (
              label, success, reached, fmt(flight_time, '%.2f s'), dist,
              fmt(res['mean_speed'], '%.2f m/s'), fmt(res['max_speed'], '%.2f m/s'),
              fmt(res['min_clearance'], '%.3f m'), NEAR, fmt(near, '%.2f m/s'),
              FAR, fmt(far, '%.2f m/s')), flush=True)
    out_dir = os.environ.get('DEMO_OUT_DIR') or tempfile.mkdtemp(prefix='eva_planner_')
    with open(os.path.join(out_dir, label + '.json'), 'w') as f:
        json.dump(res, f, indent=1)


if __name__ == '__main__':
    main()
