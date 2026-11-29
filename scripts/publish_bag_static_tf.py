#!/usr/bin/env python3
"""Publish every /tf_static transform stored in a rosbag as ONE latched message.

Why: recorded bags hold /tf_static as several separate messages (robot body,
camera, LiDAR, GPS). `rosbag play` republishes them on a latched topic that
only keeps the LAST message, so late subscribers (gmapping) miss the robot
body transforms and every scan is dropped (see design-decisions, "TF_STATIC
REPLAY TRAP"). This node reads all of them from the bag and publishes the
complete set once via tf2_ros.StaticTransformBroadcaster.

Use it together with:  rosbag play --clock <bag> /tf_static:=/tf_static_bag

Usage:
    rosrun rr100_navigation publish_bag_static_tf.py <path/to/input.bag>
"""
import os
import sys

import rosbag
import rospy
import tf2_ros


def read_static_transforms(bag_path):
    """Return the static transforms in the bag, one per child frame."""
    by_child = {}
    with rosbag.Bag(bag_path) as bag:
        for _, msg, _ in bag.read_messages(topics=['/tf_static']):
            for t in msg.transforms:
                # A child frame has exactly one parent; a later message for the
                # same child replaces the earlier one.
                by_child[t.child_frame_id] = t
    return list(by_child.values())


def main():
    args = rospy.myargv(argv=sys.argv)
    if len(args) != 2:
        sys.stderr.write('usage: publish_bag_static_tf.py <input.bag>\n')
        return 2
    bag_path = os.path.expanduser(args[1])
    if not os.path.isfile(bag_path):
        sys.stderr.write('bag not found: %s\n' % bag_path)
        return 2

    transforms = read_static_transforms(bag_path)
    if not transforms:
        sys.stderr.write('no /tf_static messages in %s\n' % bag_path)
        return 1

    rospy.init_node('bag_static_tf')
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(transforms)
    # Same wording as the script used for the earlier gmapping runs; the
    # launcher waits for this line.
    print('published %d static transforms' % len(transforms), flush=True)
    rospy.spin()
    return 0


if __name__ == '__main__':
    sys.exit(main())
