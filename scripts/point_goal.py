#!/usr/bin/env python3
"""
point_goal.py — turn an RViz "Publish Point" click into a move_base goal.

A clicked point has no heading. The goal heading is set to the direction
from the robot to the point, so a car-like robot (RR100, min turning
radius 0.5 m) is not forced to manoeuvre into an arbitrary final heading.

  in : /clicked_point   (geometry_msgs/PointStamped, RViz "Publish Point")
  out: move_base action  (move_base_msgs/MoveBaseAction)

Each new click replaces the current goal.
"""
import math

import actionlib
import rospy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped for tf2 transform)
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


class PointGoal:
    def __init__(self):
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("point_goal: waiting for move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("point_goal: ready - use 'Publish Point' in RViz")

        rospy.Subscriber("/clicked_point", PointStamped, self.on_point, queue_size=1)

    def on_point(self, msg):
        try:
            if msg.header.frame_id and msg.header.frame_id != self.map_frame:
                msg = self.tf_buffer.transform(msg, self.map_frame, rospy.Duration(0.5))
            robot = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.5))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn("point_goal: TF not available, goal ignored: %s", e)
            return

        rx = robot.transform.translation.x
        ry = robot.transform.translation.y
        dx = msg.point.x - rx
        dy = msg.point.y - ry
        yaw = math.atan2(dy, dx)

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = msg.point.x
        goal.target_pose.pose.position.y = msg.point.y
        goal.target_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(yaw / 2.0)

        rospy.loginfo("point_goal: goal (%.2f, %.2f) in %s, %.2f m away, heading %.0f deg",
                      msg.point.x, msg.point.y, self.map_frame,
                      math.hypot(dx, dy), math.degrees(yaw))
        self.client.send_goal(goal, done_cb=self.on_done)

    def on_done(self, state, _result):
        names = {GoalStatus.SUCCEEDED: "REACHED", GoalStatus.ABORTED: "ABORTED (no path / stuck)",
                 GoalStatus.PREEMPTED: "replaced or cancelled"}
        rospy.loginfo("point_goal: %s", names.get(state, "ended, state %d" % state))


if __name__ == "__main__":
    rospy.init_node("point_goal")
    PointGoal()
    rospy.spin()
