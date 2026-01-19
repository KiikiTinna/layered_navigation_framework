#!/usr/bin/env python3
"""
Publisher for person pose with position and orientation
Converts yaw angle to quaternion correctly
"""

import rospy
import math
from geometry_msgs.msg import PoseStamped

def publish_person_pose():
    rospy.init_node('person_pose_publisher', anonymous=True)
    
    # Get parameters
    x = rospy.get_param('~x', -2.4)
    y = rospy.get_param('~y', -1.3)
    z = rospy.get_param('~z', 0.0)
    yaw = rospy.get_param('~yaw', 0.0)  # in radians
    
    # Convert yaw to quaternion (CORRECT WAY)
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    
    # Create publisher
    pub = rospy.Publisher('/person_pose', PoseStamped, queue_size=10, latch=True)
    
    # Create message
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    msg.pose.orientation.x = 0.0
    msg.pose.orientation.y = 0.0
    msg.pose.orientation.z = qz
    msg.pose.orientation.w = qw
    
    rate = rospy.Rate(1)  # 1 Hz
    
    rospy.loginfo(f"Publishing person pose at ({x:.2f}, {y:.2f}) with yaw={yaw:.2f} rad ({math.degrees(yaw):.1f}°)")
    rospy.loginfo(f"  Quaternion: z={qz:.3f}, w={qw:.3f}")
    
    while not rospy.is_shutdown():
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()

if __name__ == '__main__':
    try:
        publish_person_pose()
    except rospy.ROSInterruptException:
        pass
