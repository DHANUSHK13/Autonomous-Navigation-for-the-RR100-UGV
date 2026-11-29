#!/usr/bin/env python3
"""Health-monitor worker of the RR100 Mode Launcher.

Runs as its own process, one per ROS master: the GUI holds no ROS connection
itself, so when rr100.service (and with it the master) restarts, the GUI just
starts a fresh worker. Prints one JSON status line every 0.5 s on stdout.

Arguments:  --topics /a,/b,...   --tf parent>child,parent>child,...
"""
import argparse
import collections
import json
import math
import os
import signal
import sys
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

try:
    from move_base_msgs.msg import MoveBaseActionResult
except ImportError:            # navigation packages missing: no goal readout
    MoveBaseActionResult = None

WINDOW = 2.0      # s, window for the rate estimate
PERIOD = 0.5      # s between status lines

TYPED = {
    '/rr100_steering_controller/odom': Odometry,
    '/odom_filtered': Odometry,
    '/imu/um7/data': Imu,
    '/scan_filtered': LaserScan,
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TopicStat:
    def __init__(self):
        self.times = collections.deque()
        self.count = 0
        self.last = None
        self.lock = threading.Lock()

    def tick(self):
        now = time.monotonic()
        with self.lock:
            self.times.append(now)
            self.count += 1
            self.last = now
            while self.times and now - self.times[0] > WINDOW:
                self.times.popleft()

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            while self.times and now - self.times[0] > WINDOW:
                self.times.popleft()
            if len(self.times) >= 2:
                span = max(self.times[-1] - self.times[0], 1e-3)
                hz = (len(self.times) - 1) / span
            else:
                hz = 0.0
            return {'hz': round(hz, 1), 'count': self.count,
                    'age': None if self.last is None else round(now - self.last, 2)}


class Worker:
    def __init__(self, topics, tf_pairs):
        self.stats = {t: TopicStat() for t in topics}
        self.tf_pairs = tf_pairs
        self.ekf = {}
        self.nav = {}
        self.scan_delay = None
        self.subs = []
        for t in topics:
            typ = TYPED.get(t, rospy.AnyMsg)
            self.subs.append(rospy.Subscriber(t, typ, self._cb, callback_args=t,
                                              queue_size=5, tcp_nodelay=True))
        self.subs.append(rospy.Subscriber('/move_base/current_goal', PoseStamped, self._goal_cb))
        if MoveBaseActionResult is not None:
            self.subs.append(rospy.Subscriber('/move_base/result', MoveBaseActionResult,
                                              self._result_cb))
        self.buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.listener = tf2_ros.TransformListener(self.buffer)

    def _cb(self, msg, topic):
        self.stats[topic].tick()
        if topic == '/rr100_steering_controller/odom':
            self.ekf['in_odom_vx'] = msg.twist.twist.linear.x
            self.ekf['in_odom_wz'] = msg.twist.twist.angular.z
            self.ekf['in_odom_yaw_deg'] = math.degrees(yaw_of(msg.pose.pose.orientation))
        elif topic == '/imu/um7/data':
            self.ekf['in_imu_wz'] = msg.angular_velocity.z
        elif topic == '/odom_filtered':
            p = msg.pose.pose
            self.ekf.update({
                'out_x': p.position.x, 'out_y': p.position.y,
                'out_yaw_deg': math.degrees(yaw_of(p.orientation)),
                'out_vx': msg.twist.twist.linear.x, 'out_wz': msg.twist.twist.angular.z,
                'out_var_x': msg.pose.covariance[0], 'out_var_y': msg.pose.covariance[7],
                'out_var_yaw': msg.pose.covariance[35]})
        elif topic == '/scan_filtered':
            now = rospy.Time.now()
            if not now.is_zero():
                self.scan_delay = (now - msg.header.stamp).to_sec()

    def _goal_cb(self, msg):
        self.nav['goal'] = [round(msg.pose.position.x, 2), round(msg.pose.position.y, 2)]
        self.nav['goal_time'] = time.time()

    def _result_cb(self, msg):
        self.nav['result'] = {'status': msg.status.status, 'text': msg.status.text,
                              'time': time.time()}

    def tf_status(self):
        out = {}
        now = rospy.Time.now()
        for parent, child in self.tf_pairs:
            key = '%s>%s' % (parent, child)
            try:
                t = self.buffer.lookup_transform(parent, child, rospy.Time(0))
                age = None if now.is_zero() else (now - t.header.stamp).to_sec()
                out[key] = {'ok': True, 'age': None if age is None else round(age, 2),
                            'xy': [round(t.transform.translation.x, 2),
                                   round(t.transform.translation.y, 2)]}
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                out[key] = {'ok': False, 'age': None}
        return out

    def status(self):
        try:
            sim = bool(rospy.get_param('/use_sim_time', False))
        except Exception:
            sim = None
        return {'time': time.time(),
                'topics': {t: s.snapshot() for t, s in self.stats.items()},
                'tf': self.tf_status(),
                'ekf': {k: round(v, 5) for k, v in self.ekf.items()},
                'nav': dict(self.nav),
                'sim_time': sim,
                'scan_delay': None if self.scan_delay is None else round(self.scan_delay, 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topics', default='')
    ap.add_argument('--tf', default='')
    a = ap.parse_args(rospy.myargv(argv=sys.argv)[1:])
    topics = [t for t in a.topics.split(',') if t]
    pairs = [tuple(p.split('>', 1)) for p in a.tf.split(',') if '>' in p]

    rospy.init_node('rr100_launcher_monitor', anonymous=True, disable_signals=True)

    # Shut down through rospy on SIGTERM/SIGINT so the node is unregistered
    # from the master (otherwise dead /rr100_launcher_monitor_* names pile up).
    def stop(*_):
        rospy.signal_shutdown('launcher monitor stopped')
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    # Remove registrations left by monitors/RViz of earlier sessions (only
    # nodes whose port refuses connections; see session.cleanup_stale_nodes).
    def cleanup():
        try:
            sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
            from launcher_core.session import cleanup_stale_nodes
            removed = cleanup_stale_nodes(skip=(rospy.get_name(),))
            if removed:
                sys.stderr.write('removed stale registrations: %s\n' % ', '.join(removed))
        except Exception as e:
            sys.stderr.write('stale cleanup skipped: %s\n' % e)
    threading.Thread(target=cleanup, daemon=True).start()

    w = Worker(topics, pairs)
    while not rospy.is_shutdown():
        try:
            sys.stdout.write(json.dumps(w.status()) + '\n')
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            rospy.signal_shutdown('launcher window has gone away')
            break
        time.sleep(PERIOD)
    time.sleep(0.5)      # let rospy finish unregistering


if __name__ == '__main__':
    main()
