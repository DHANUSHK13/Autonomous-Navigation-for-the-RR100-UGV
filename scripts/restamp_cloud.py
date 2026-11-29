#!/usr/bin/env python3
"""
restamp_cloud.py -- timestamp-harmonization node (rr100_navigation).

The RR100's vendor bringup (rr100.service) starts the Ouster in its default
TIME_FROM_INTERNAL_OSC mode, so /ouster/points is stamped from the sensor's
power-on oscillator instead of ROS wall-clock time. That clock disagrees with
odom / EKF / TF, which makes slam_toolbox's odom->base_footprint lookup fail at
every scan's timestamp (no map is ever built).

Rather than restart the shared robot's LiDAR (which lives inside the single
rr100.service node graph and cannot be killed without taking the base layer
down with it), this node leaves the vendor stack completely untouched. It
subscribes to /ouster/points, overwrites ONLY the header stamp with the current
ROS time, and republishes on /ouster/points_rostime. The point data and the
frame_id are passed through unchanged. Everything downstream
(pointcloud_to_laserscan, laser_filters, slam_toolbox) then runs on one
consistent wall clock.

Parameters (nothing hard-coded):
    ~input_topic   (default: /ouster/points)
    ~output_topic  (default: /ouster/points_rostime)
"""

import rospy
from sensor_msgs.msg import PointCloud2


class CloudRestamper:
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/ouster/points")
        self.output_topic = rospy.get_param("~output_topic",
                                            "/ouster/points_rostime")

        # queue_size=1 + tcp_nodelay: always forward the freshest cloud with
        # minimal added latency. A large buff_size prevents TCP refragmentation
        # stalls on the ~1 MB point cloud.
        self.pub = rospy.Publisher(self.output_topic, PointCloud2,
                                   queue_size=1, tcp_nodelay=True)
        self.sub = rospy.Subscriber(self.input_topic, PointCloud2,
                                    self.callback, queue_size=1,
                                    tcp_nodelay=True, buff_size=2 ** 24)

        rospy.loginfo("restamp_cloud: %s -> %s (stamping with ros::Time::now)",
                      self.input_topic, self.output_topic)

    def callback(self, msg):
        # Overwrite ONLY the timestamp; frame_id and all point data pass through.
        msg.header.stamp = rospy.Time.now()
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("restamp_cloud")
    CloudRestamper()
    rospy.spin()
