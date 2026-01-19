#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Publishes person pose as both PoseStamped and PointCloud2 (obstacle)
Used for baseline testing where person is treated as a static obstacle
"""

import struct

import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

# Try to support both tf and tf_conversions namespaces for transformations
try:
    from tf.transformations import quaternion_from_euler
except ImportError:
    from tf_conversions.transformations import quaternion_from_euler


class PersonPublisher(object):
    def __init__(self):
        # Parameters
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.x = float(rospy.get_param("~x", -2.0))
        self.y = float(rospy.get_param("~y", 4.4))
        self.z = float(rospy.get_param("~z", 0.0))
        self.yaw = float(rospy.get_param("~yaw", 0.0))

        # Publishers
        self.pose_pub = rospy.Publisher(
            "/person_pose", PoseStamped, queue_size=1, latch=True
        )
        self.cloud_pub = rospy.Publisher(
            "/person_obstacle", PointCloud2, queue_size=1, latch=True
        )

        rate_hz = float(rospy.get_param("~rate", 5.0))
        self.rate = rospy.Rate(rate_hz)

        rospy.loginfo(
            "PersonPublisher running at (x=%.3f, y=%.3f, z=%.3f, yaw=%.3f) in frame '%s'",
            self.x, self.y, self.z, self.yaw, self.frame_id
        )

    def run(self):
        while not rospy.is_shutdown():
            self.publish_pose()
            self.publish_pointcloud()
            self.rate.sleep()

    def publish_pose(self):
        msg = PoseStamped()
        msg.header = Header()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id

        msg.pose.position.x = self.x
        msg.pose.position.y = self.y
        msg.pose.position.z = self.z

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self.pose_pub.publish(msg)

    def publish_pointcloud(self):
        """Publishes person location as a PointCloud2 obstacle for baseline costmap"""
        cloud = PointCloud2()
        cloud.header.stamp = rospy.Time.now()
        cloud.header.frame_id = self.frame_id

        cloud.height = 1
        cloud.width = 1

        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        cloud.is_bigendian = False
        cloud.point_step = 12  # 3 * 4 bytes
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True

        cloud.data = struct.pack("fff", self.x, self.y, self.z)

        self.cloud_pub.publish(cloud)


if __name__ == "__main__":
    rospy.init_node("publish_person_baseline")
    node = PersonPublisher()
    node.run()
