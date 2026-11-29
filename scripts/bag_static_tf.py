#!/usr/bin/env python3
# Publishes all /tf_static transforms from a bag as ONE latched message (fixes the tf_static replay trap).
import rospy, rosbag, tf2_ros
rospy.init_node('bag_static_tf')
bag_path = rospy.myargv()[1]
tfs = {}
with rosbag.Bag(bag_path) as b:
    for _, m, _ in b.read_messages(topics=['/tf_static']):
        for t in m.transforms:
            tfs[t.child_frame_id] = t
tf2_ros.StaticTransformBroadcaster().sendTransform(list(tfs.values()))
print('published', len(tfs), 'static transforms in one message')
rospy.spin()
