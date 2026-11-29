#!/usr/bin/env python3
"""
umb_drive.py - drive the RR100 straight (zero steering) for a fixed DISTANCE, then stop.
Slow, with an obstacle guard and immediate hand-over to the joystick.

Publishes geometry_msgs/Twist on /cmd_vel = the 'external' input of the vendor twist_mux
(priority 1, lowest). Distance is measured from wheel odometry.

  rosrun rr100_navigation umb_drive.py --dist 0.7     # pre-roll
  rosrun rr100_navigation umb_drive.py --dist 4.0     # measured run

SAFETY - the script stops and EXITS (never resumes) when any of these happens:
  * any joystick input: a button pressed or a stick/switch moved (vs. the rest state
    captured at start). Pressing the enable (deadman) button with the stick centred makes
    twist_mux switch to the joystick's zero command = immediate brake, and the script aborts,
    so letting go of the joystick afterwards does NOT restart the auto drive.
  * joystick e-stop (/rr100/estop_cmd == True)
  * an obstacle in /scan_filtered inside the stop zone ahead, or too close to either side
  * the scan or odometry stream goes stale (> 0.5 s)
  * Ctrl-C, distance reached, or the time limit
The LiDAR 2D scan only contains obstacles taller than ~12 cm above the floor (height band of
pointcloud_to_laserscan) - low objects, cables and glass are NOT seen. Keep the lane clear.

Footprint defaults are conservative estimates from the URDF (wheels at x = +/-0.30 m, radius
0.21 m, track 0.50 m); measure the real robot and pass --front/--rear/--half_width if needed.
"""
import argparse
import math

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool

S = {"pos": None, "t_odom": None, "scan": None, "t_scan": None,
     "joy0": None, "joy_moved": None, "estop": False, "t_joy": None}


def odom_cb(m):
    S["pos"] = (m.pose.pose.position.x, m.pose.pose.position.y)
    S["t_odom"] = rospy.Time.now()


def scan_cb(m):
    S["scan"] = m
    S["t_scan"] = rospy.Time.now()


def estop_cb(m):
    if m.data:
        S["estop"] = True


def joy_cb(m, ax_tol):
    S["t_joy"] = rospy.Time.now()
    if S["joy0"] is None:
        S["joy0"] = (list(m.axes), list(m.buttons))
        return
    a0, b0 = S["joy0"]
    for i, (a, b) in enumerate(zip(m.axes, a0)):
        if abs(a - b) > ax_tol:
            S["joy_moved"] = S["joy_moved"] or "axis %d moved (%.2f -> %.2f)" % (i, b, a)
    for i, (a, b) in enumerate(zip(m.buttons, b0)):
        if a != b:
            S["joy_moved"] = S["joy_moved"] or "button %d changed" % i


def obstacle(scan, a, direction):
    """Return a reason string if something is in the stop zone, else None."""
    r = np.asarray(scan.ranges, dtype=float)
    ang = scan.angle_min + np.arange(r.size) * scan.angle_increment
    with np.errstate(invalid="ignore"):  # NaN beams from laser_filters are expected
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
    x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
    if direction < 0:
        x = -x  # driving backwards: mirror so 'ahead' is +x
        front, rear = a.rear, a.front
    else:
        front, rear = a.front, a.rear
    inside = (x > -rear) & (x < front) & (np.abs(y) < a.half_width)  # own body / mast
    x, y = x[~inside], y[~inside]
    ahead = (x >= front) & (x < front + a.stop_dist) & (np.abs(y) < a.half_width + a.side_margin)
    side = (x > -rear) & (x < front) & (np.abs(y) < a.half_width + a.side_margin)
    if side.sum() >= a.min_pts:
        return "obstacle BESIDE the robot (%.2f m from its side)" % (np.abs(y[side]).min() - a.half_width)
    if ahead.sum() >= a.min_pts:
        return "obstacle AHEAD at %.2f m from the bumper" % (x[ahead].min() - front)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dist", type=float, required=True, help="distance to drive [m]")
    ap.add_argument("--speed", type=float, default=0.2,
                    help="forward speed [m/s], max 0.4 (joystick SLOW mode tops out at 1.0)")
    ap.add_argument("--reverse", action="store_true", help="drive backwards")
    ap.add_argument("--cmd", default="/cmd_vel")
    ap.add_argument("--odom", default="/rr100_steering_controller/odom")
    ap.add_argument("--scan", default="/scan_filtered")
    ap.add_argument("--joy", default="/joy_teleop/joy")
    ap.add_argument("--estop", default="/rr100/estop_cmd")
    ap.add_argument("--front", type=float, default=0.60, help="base_link -> front bumper [m]")
    ap.add_argument("--rear", type=float, default=0.60, help="base_link -> rear bumper [m]")
    ap.add_argument("--half_width", type=float, default=0.40, help="half robot width [m]")
    ap.add_argument("--stop_dist", type=float, default=0.60, help="free distance required ahead [m]")
    ap.add_argument("--side_margin", type=float, default=0.12, help="free margin required at the sides [m]")
    ap.add_argument("--min_pts", type=int, default=3, help="scan points needed to trigger a stop")
    ap.add_argument("--axis_tol", type=float, default=0.15, help="joystick axis change that aborts")
    ap.add_argument("--no_joy", action="store_true", help="allow running without a joystick (NOT recommended)")
    a = ap.parse_args(rospy.myargv()[1:])
    if not 0.0 < a.speed <= 0.4:
        ap.error("--speed must be in (0, 0.4] m/s")
    rospy.init_node("umb_drive", anonymous=True)

    pub = rospy.Publisher(a.cmd, Twist, queue_size=1)
    rospy.Subscriber(a.odom, Odometry, odom_cb, queue_size=1)
    rospy.Subscriber(a.scan, LaserScan, scan_cb, queue_size=1)
    rospy.Subscriber(a.joy, Joy, joy_cb, callback_args=a.axis_tol, queue_size=5)
    rospy.Subscriber(a.estop, Bool, estop_cb, queue_size=5)
    stop = Twist()
    rospy.on_shutdown(lambda: [pub.publish(stop) for _ in range(5)])

    # ---- wait for all inputs --------------------------------------------------------------
    t0 = rospy.Time.now()
    while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < 3.0:
        if S["pos"] and S["scan"] and (S["joy0"] or a.no_joy):
            break
        rospy.sleep(0.05)
    if not S["pos"]:
        rospy.logerr("no odometry on %s - abort", a.odom); return
    if not S["scan"]:
        rospy.logerr("no scan on %s - abort (is laserscan.launch running?)", a.scan); return
    if not S["joy0"] and not a.no_joy:
        rospy.logerr("no joystick messages on %s - switch the joystick on (or --no_joy)", a.joy); return
    if S["estop"]:
        rospy.logerr("e-stop is active - release it first"); return
    direction = -1.0 if a.reverse else 1.0
    why = obstacle(S["scan"], a, direction)
    if why:
        rospy.logerr("refusing to start: %s", why); return

    rospy.sleep(0.5)  # let the publisher connect to twist_mux
    S["joy_moved"] = None  # ignore anything before the actual start
    start = S["pos"]
    limit = abs(a.dist / a.speed) * 1.5 + 3.0
    cmd = Twist()
    cmd.linear.x = direction * a.speed  # angular.z = linear.y = 0 -> zero steering, no crab
    rate = rospy.Rate(20)
    t0 = rospy.Time.now()
    print("driving %.2f m at %.2f m/s %s. Touch the joystick or hit e-stop to take over."
          % (a.dist, a.speed, "BACKWARDS" if a.reverse else "forward"))
    reason = None
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        d = math.hypot(S["pos"][0] - start[0], S["pos"][1] - start[1])
        if d >= a.dist:
            reason = "distance reached"; break
        if S["estop"]:
            reason = "E-STOP pressed"; break
        if S["joy_moved"]:
            reason = "JOYSTICK TAKEOVER: " + S["joy_moved"]; break
        if not a.no_joy and (now - S["t_joy"]).to_sec() > 0.5:
            reason = "joystick messages stopped"; break
        if (now - S["t_scan"]).to_sec() > 0.5 or (now - S["t_odom"]).to_sec() > 0.5:
            reason = "scan/odometry stale"; break
        why = obstacle(S["scan"], a, direction)
        if why:
            reason = why; break
        if (now - t0).to_sec() > limit:
            reason = "time limit - robot not moving? (e-stop / joystick active?)"; break
        pub.publish(cmd)
        rate.sleep()
    for _ in range(20):  # 1 s of explicit zeros
        pub.publish(stop)
        rate.sleep()
    rospy.sleep(0.5)
    d = math.hypot(S["pos"][0] - start[0], S["pos"][1] - start[1])
    (print if reason == "distance reached" else rospy.logwarn)(
        "STOPPED: %s. odometry distance %.3f m" % (reason, d))


if __name__ == "__main__":
    main()
