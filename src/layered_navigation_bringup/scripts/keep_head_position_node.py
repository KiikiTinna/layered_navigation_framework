#!/usr/bin/env python3
"""
keep_head_position_node.py
--------------------------
Keeps Pepper's head at a fixed (yaw, pitch) pose using the NAOqi joint-angle action.

Parameters:
- ~head_action (string): action name
- ~period (float): seconds between commands
- ~yaw (float): HeadYaw [rad]
- ~pitch (float): HeadPitch [rad]
- ~speed (float): action speed
"""

import rospy
import actionlib
from naoqi_bridge_msgs.msg import JointAnglesWithSpeedAction as JointAnglesAction
from naoqi_bridge_msgs.msg import JointAnglesWithSpeedGoal as JointAnglesGoal


class KeepHeadPositionNode:
    def __init__(self):
        self.action_name = rospy.get_param("~head_action", "/pepper_robot/pose/joint_angles_action")
        self.period = rospy.get_param("~period", 5.0)

        self.yaw = rospy.get_param("~yaw", 0.0)
        self.pitch = rospy.get_param("~pitch", -0.1)  # "natural" slight-down default
        self.speed = rospy.get_param("~speed", 0.15)

        self.client = actionlib.SimpleActionClient(self.action_name, JointAnglesAction)
        rospy.loginfo("Waiting for head action server: %s", self.action_name)
        if not self.client.wait_for_server(rospy.Duration(10.0)):
            rospy.logwarn("Head action server not available after 10s: %s", self.action_name)

        self.timer = rospy.Timer(rospy.Duration(max(0.1, self.period)), self._tick)
        self._send()

        rospy.loginfo("KeepHeadPositionNode running. yaw=%.3f pitch=%.3f period=%.1fs", self.yaw, self.pitch, self.period)

    def _send(self):
        goal = JointAnglesGoal()
        goal.joint_angles.joint_names = ["HeadYaw", "HeadPitch"]
        goal.joint_angles.joint_angles = [self.yaw, self.pitch]
        goal.joint_angles.speed = self.speed
        goal.joint_angles.relative = 0
        self.client.send_goal(goal)

    def _tick(self, _evt):
        self._send()


def main():
    rospy.init_node("keep_head_position_node")
    KeepHeadPositionNode()
    rospy.spin()


if __name__ == "__main__":
    main()

