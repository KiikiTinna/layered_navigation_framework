#!/usr/bin/env python3
"""
stop_and_slow_zone_node.py
--------------------------
Speed adaptation around a detected person pose.

- Slow zone: inside slow_radius, outgoing cmd_vel is scaled by speed_scaling.
- Stop band: a thin band near slow_radius with an angular stop arc; on first entry,
  robot halts for stop_delay seconds, then continues in slow mode.
- Reset: when robot reaches its current goal, stop flag is cleared.

All topics and parameters are configurable via ROS params.
"""

import math
from dataclasses import dataclass

import rospy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped, Point
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class ZoneConfig:
    slow_radius: float = 2.0
    speed_scaling: float = 0.5

    stop_band_thickness: float = 0.1
    stop_front_yaw_rad: float = 0.0
    stop_arc_width_deg: float = 90.0
    stop_delay: float = 8.0

    goal_reset_distance: float = 0.3

    marker_frame: str = "map"
    marker_period: float = 1.0


class StopAndSlowZoneNode:
    def __init__(self):
        # Params (behavior)
        self.cfg = ZoneConfig(
            slow_radius=rospy.get_param("~slow_radius", 2.0),
            speed_scaling=rospy.get_param("~speed_scaling", 0.5),
            stop_band_thickness=rospy.get_param("~stop_band_thickness", 0.1),
            stop_front_yaw_rad=rospy.get_param("~stop_front_yaw_rad", 0.0),
            stop_arc_width_deg=rospy.get_param("~stop_arc_width_deg", 90.0),
            stop_delay=rospy.get_param("~stop_delay", 8.0),
            goal_reset_distance=rospy.get_param("~goal_reset_distance", 0.3),
            marker_frame=rospy.get_param("~marker_frame", "map"),
            marker_period=rospy.get_param("~marker_period", 1.0),
        )

        # Params (topics)
        self.person_topic = rospy.get_param("~person_topic", "/person_pose")
        self.pose_topic = rospy.get_param("~pose_topic", "/amcl_pose")
        self.cmd_in_topic = rospy.get_param("~cmd_vel_in", "/move_base/cmd_vel")
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base/current_goal")

        self.stop_out_topic = rospy.get_param("~stop_cmd_vel_out", "/stop_cmd_vel")
        self.low_out_topic = rospy.get_param("~low_speed_cmd_vel_out", "/low_speed_cmd_vel")
        self.marker_topic = rospy.get_param("~marker_topic", "/zone_markers")

        # State
        self.person_x = None
        self.person_y = None

        self.current_goal = None  # PoseStamped

        self.stopped = False
        self.in_slow_mode = False
        self.has_stopped_once = False
        self.stop_start_time = None

        # Pub/Sub
        self.pub_stop = rospy.Publisher(self.stop_out_topic, Twist, queue_size=10)
        self.pub_low = rospy.Publisher(self.low_out_topic, Twist, queue_size=10)
        self.pub_marker = rospy.Publisher(self.marker_topic, Marker, queue_size=10)

        rospy.Subscriber(self.person_topic, PoseStamped, self.person_pose_cb)
        rospy.Subscriber(self.pose_topic, PoseWithCovarianceStamped, self.pose_cb)
        rospy.Subscriber(self.cmd_in_topic, Twist, self.cmd_vel_cb)
        rospy.Subscriber(self.goal_topic, PoseStamped, self.goal_cb)

        self.timer = rospy.Timer(rospy.Duration(self.cfg.marker_period), self.publish_markers)

        rospy.loginfo(
            "StopAndSlowZoneNode running. person_topic=%s pose_topic=%s cmd_in=%s",
            self.person_topic, self.pose_topic, self.cmd_in_topic
        )

    # --------- geometry checks ---------

    def in_slow_zone(self, x: float, y: float) -> bool:
        if self.person_x is None or self.person_y is None:
            return False
        dx = x - self.person_x
        dy = y - self.person_y
        return dx * dx + dy * dy <= self.cfg.slow_radius * self.cfg.slow_radius

    def in_stop_zone(self, x: float, y: float) -> bool:
        if self.person_x is None or self.person_y is None:
            return False

        dx = x - self.person_x
        dy = y - self.person_y
        r = math.hypot(dx, dy)
        theta = math.atan2(dy, dx)

        half_t = self.cfg.stop_band_thickness * 0.5
        in_radial = (self.cfg.slow_radius - half_t) <= r <= (self.cfg.slow_radius + half_t)

        arc_half = math.radians(self.cfg.stop_arc_width_deg) * 0.5
        ang_diff = wrap_pi(theta - self.cfg.stop_front_yaw_rad)
        in_arc = abs(ang_diff) <= arc_half

        return in_radial and in_arc

    # --------- callbacks ---------

    def person_pose_cb(self, msg: PoseStamped) -> None:
        self.person_x = msg.pose.position.x
        self.person_y = msg.pose.position.y
        rospy.loginfo_throttle(5.0, "Slow/stop center: (%.2f, %.2f)", self.person_x, self.person_y)

    def goal_cb(self, msg: PoseStamped) -> None:
        self.current_goal = msg

    def pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        # Updates state machine based on robot pose relative to person zones.
        if self.person_x is None:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        now = rospy.Time.now()

        in_stop = self.in_stop_zone(x, y)
        in_slow = self.in_slow_zone(x, y)

        # Stop behavior: stop once when entering stop band, then allow slow motion after delay
        if in_stop and not self.has_stopped_once:
            if not self.stopped:
                self.pub_stop.publish(Twist())
                self.stop_start_time = now
                self.stopped = True
                self.in_slow_mode = False
                self.has_stopped_once = True
                rospy.loginfo("Entered stop band: HALT.")
            else:
                if self.stop_start_time is not None and (now - self.stop_start_time).to_sec() >= self.cfg.stop_delay:
                    self.in_slow_mode = True

        # Slow zone: scale cmd_vel
        elif in_slow:
            self.stopped = False
            self.in_slow_mode = True
            self.stop_start_time = None

        # Outside zones: normal cmd_vel
        else:
            self.stopped = False
            self.in_slow_mode = False
            self.stop_start_time = None

        # Reset stop-once flag when reaching goal
        if self.current_goal is not None and self.has_stopped_once:
            gx = self.current_goal.pose.position.x
            gy = self.current_goal.pose.position.y
            if math.hypot(x - gx, y - gy) <= self.cfg.goal_reset_distance:
                self.has_stopped_once = False
                rospy.loginfo("Reached goal: stop flag reset.")

    def cmd_vel_cb(self, cmd: Twist) -> None:
        # Enforce stop / slow scaling.
        if self.stopped and not self.in_slow_mode:
            return

        if self.in_slow_mode:
            scaled = Twist()
            scaled.linear.x = cmd.linear.x * self.cfg.speed_scaling
            scaled.linear.y = cmd.linear.y * self.cfg.speed_scaling
            scaled.linear.z = cmd.linear.z * self.cfg.speed_scaling
            scaled.angular.x = cmd.angular.x * self.cfg.speed_scaling
            scaled.angular.y = cmd.angular.y * self.cfg.speed_scaling
            scaled.angular.z = cmd.angular.z * self.cfg.speed_scaling
            self.pub_low.publish(scaled)
        else:
            self.pub_low.publish(cmd)

    # --------- markers ---------

    def publish_markers(self, _evt) -> None:
        if self.person_x is None or self.person_y is None:
            return

        now = rospy.Time.now()

        # Stop arc (line strip)
        arc = Marker()
        arc.header.frame_id = self.cfg.marker_frame
        arc.header.stamp = now
        arc.ns, arc.id = "stop_arc", 0
        arc.type, arc.action = Marker.LINE_STRIP, Marker.ADD
        arc.pose.orientation.w = 1.0
        arc.scale.x = self.cfg.stop_band_thickness
        arc.color = ColorRGBA(1.0, 0.0, 0.0, 0.95)
        arc.lifetime = rospy.Duration(self.cfg.marker_period)

        segs = 60
        arc_half = math.radians(self.cfg.stop_arc_width_deg) * 0.5
        start = self.cfg.stop_front_yaw_rad - arc_half
        end = self.cfg.stop_front_yaw_rad + arc_half
        for i in range(segs + 1):
            t = start + (end - start) * (i / float(segs))
            arc.points.append(Point(
                x=self.person_x + self.cfg.slow_radius * math.cos(t),
                y=self.person_y + self.cfg.slow_radius * math.sin(t),
                z=0.01
            ))
        self.pub_marker.publish(arc)

        # Slow zone (cylinder)
        cyl = Marker()
        cyl.header.frame_id = self.cfg.marker_frame
        cyl.header.stamp = now
        cyl.ns, cyl.id = "slow_zone", 1
        cyl.type, cyl.action = Marker.CYLINDER, Marker.ADD
        cyl.pose.position.x = self.person_x
        cyl.pose.position.y = self.person_y
        cyl.pose.position.z = 0.0
        cyl.scale.x = cyl.scale.y = 2.0 * self.cfg.slow_radius
        cyl.scale.z = 0.01
        cyl.color = ColorRGBA(0.0, 0.0, 1.0, 0.3)
        cyl.lifetime = rospy.Duration(self.cfg.marker_period)
        self.pub_marker.publish(cyl)


def main() -> None:
    rospy.init_node("stop_and_slow_zone_node")
    StopAndSlowZoneNode()
    rospy.spin()


if __name__ == "__main__":
    main()

