#!/usr/bin/env python3
"""
head_person_tracking_node.py
----------------------------
Pepper head-orientation behavior for acknowledging a person.

Behavior:
- If zone_state == "STOPPED": turn head to look toward the person.
- Otherwise: return to neutral head pose.

Inputs:
- /person_pose (geometry_msgs/PoseStamped)  [can be in any frame; TF is used]
- /amcl_pose   (geometry_msgs/PoseWithCovarianceStamped)
- /robot_zone_state (std_msgs/String)  (optional; can be disabled)

Output:
- JointAnglesWithSpeedAction goal for HeadYaw/HeadPitch
"""

import math
import rospy
import actionlib

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import String

from naoqi_bridge_msgs.msg import JointAnglesWithSpeedAction as JointAnglesAction
from naoqi_bridge_msgs.msg import JointAnglesWithSpeedGoal as JointAnglesGoal

import tf2_ros
import tf2_geometry_msgs  # noqa: F401 (needed for tf2 conversions)


def _yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class HeadPersonTrackingNode:
    def __init__(self):
        # Params
        self.action_name = rospy.get_param("~head_action", "/pepper_robot/pose/joint_angles_action")

        self.person_topic = rospy.get_param("~person_topic", "/person_pose")
        self.pose_topic = rospy.get_param("~pose_topic", "/amcl_pose")

        self.use_zone_state = rospy.get_param("~use_zone_state", True)
        self.zone_topic = rospy.get_param("~zone_state_topic", "/robot_zone_state")

        self.neutral_yaw = rospy.get_param("~neutral_yaw", 0.0)
        self.neutral_pitch = rospy.get_param("~neutral_pitch", 0.0)
        self.neutral_speed = rospy.get_param("~neutral_speed", 0.2)

        self.tracking_speed = rospy.get_param("~tracking_speed", 0.15)
        self.tracking_pitch = rospy.get_param("~tracking_pitch", 0.0)

        self.update_rate = rospy.get_param("~update_rate", 5.0)
        self.min_angle_change = rospy.get_param("~min_angle_change", 0.05)

        self.max_yaw = rospy.get_param("~max_yaw", 2.0)  # Pepper head yaw limit ~2.09
        self.max_pitch_up = rospy.get_param("~max_pitch_up", 0.5)
        self.max_pitch_down = rospy.get_param("~max_pitch_down", -0.7)

        self.target_frame = rospy.get_param("~target_frame", "map")  # costmap/global frame

        # TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # State
        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None

        self.person_pose_map = None  # PoseStamped in target_frame
        self.zone_state = "NORMAL"
        self.last_yaw = None
        self.last_pitch = None

        # Action client
        self.head_client = actionlib.SimpleActionClient(self.action_name, JointAnglesAction)
        rospy.loginfo("Waiting for head action server: %s", self.action_name)
        if not self.head_client.wait_for_server(rospy.Duration(10.0)):
            rospy.logwarn("Head action server not available after 10s: %s", self.action_name)

        # Subs
        rospy.Subscriber(self.pose_topic, PoseWithCovarianceStamped, self._robot_pose_cb)
        rospy.Subscriber(self.person_topic, PoseStamped, self._person_cb)
        if self.use_zone_state:
            rospy.Subscriber(self.zone_topic, String, self._zone_cb)

        # Timer
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(1e-3, self.update_rate)), self._tick)

        rospy.sleep(0.5)
        self._set_head(self.neutral_yaw, self.neutral_pitch, self.neutral_speed)
        rospy.loginfo("HeadPersonTrackingNode ready. person_topic=%s target_frame=%s", self.person_topic, self.target_frame)

    def _robot_pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_yaw = _yaw_from_quat(msg.pose.pose.orientation)

    def _zone_cb(self, msg: String) -> None:
        self.zone_state = msg.data

    def _person_cb(self, msg: PoseStamped) -> None:
        try:
            tf_pose = self.tf_buffer.transform(msg, self.target_frame, rospy.Duration(0.0))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            rospy.logwarn_throttle(2.0, "TF person pose -> %s failed: %s", self.target_frame, str(ex))
            return
        self.person_pose_map = tf_pose

    def _tick(self, _evt) -> None:
        if self.use_zone_state and self.zone_state != "STOPPED":
            # keep neutral (only set on transition to reduce chatter)
            if self.last_yaw != self.neutral_yaw or self.last_pitch != self.neutral_pitch:
                self._set_head(self.neutral_yaw, self.neutral_pitch, self.neutral_speed)
                self.last_yaw = self.neutral_yaw
                self.last_pitch = self.neutral_pitch
            return

        # STOPPED (or zone_state disabled)
        if self.person_pose_map is None or None in (self.robot_x, self.robot_y, self.robot_yaw):
            rospy.logwarn_throttle(5.0, "Missing person or robot pose for head tracking")
            return

        px = self.person_pose_map.pose.position.x
        py = self.person_pose_map.pose.position.y

        dx = px - self.robot_x
        dy = py - self.robot_y
        dist = math.hypot(dx, dy)
        if dist < 0.1:
            return

        angle_to_person = math.atan2(dy, dx)
        rel_yaw = _wrap_pi(angle_to_person - self.robot_yaw)

        yaw = max(-self.max_yaw, min(self.max_yaw, rel_yaw))
        pitch = max(self.max_pitch_down, min(self.max_pitch_up, self.tracking_pitch))

        if self.last_yaw is not None:
            if abs(yaw - self.last_yaw) < self.min_angle_change and abs(pitch - self.last_pitch) < self.min_angle_change:
                return

        self._set_head(yaw, pitch, self.tracking_speed)
        self.last_yaw, self.last_pitch = yaw, pitch

    def _set_head(self, yaw: float, pitch: float, speed: float) -> None:
        goal = JointAnglesGoal()
        goal.joint_angles.joint_names = ["HeadYaw", "HeadPitch"]
        goal.joint_angles.joint_angles = [yaw, pitch]
        goal.joint_angles.speed = speed
        goal.joint_angles.relative = 0
        self.head_client.send_goal(goal)


def main() -> None:
    rospy.init_node("head_person_tracking_node")
    HeadPersonTrackingNode()
    rospy.spin()


if __name__ == "__main__":
    main()

