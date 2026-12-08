#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Gazebo-only DRAGON CoG parabolic trajectory command node (ROS 1).

No data files are written. Record /dragon/uav/nav and /dragon/uav/cog/odom
with rosbag in a separate terminal when measurement is required.
Existing PID gains and joint commands are not modified.
"""

import math
import time

import rospy
from aerial_robot_msgs.msg import FlightNav
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8


HOVER_STATE = 5  # aerial_robot_control/include/.../flight_navigation.h


def quintic_progress(elapsed, duration):
    """Return progress s and its time derivative ds/dt, clamped at endpoints."""
    if elapsed <= 0.0:
        return 0.0, 0.0
    if elapsed >= duration:
        return 1.0, 0.0
    u = elapsed / duration
    s = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    s_dot = 30.0 * u**2 * (1.0 - u)**2 / duration
    return s, s_dot


def parabola_reference(elapsed, start_xyz, distance_x, lateral_height, duration):
    """Return desired world-frame (position_xyz, velocity_xyz) in SI units.

    x=x0+L*s, y=y0+4*h*s*(1-s), z=z0.
    """
    s, s_dot = quintic_progress(elapsed, duration)
    x0, y0, z0 = start_xyz
    pos = (
        x0 + distance_x * s,
        y0 + 4.0 * lateral_height * s * (1.0 - s),
        z0,
    )
    vel = (
        distance_x * s_dot,
        4.0 * lateral_height * (1.0 - 2.0 * s) * s_dot,
        0.0,
    )
    return pos, vel


class ParabolicTrajectoryNode:
    def __init__(self):
        self.distance_x = float(rospy.get_param("~distance_x", 1.0))
        self.lateral_height = float(rospy.get_param("~lateral_height", 0.2))
        self.duration = float(rospy.get_param("~duration", 8.0))
        self.rate_hz = float(rospy.get_param("~rate", 40.0))
        self.pre_hover_s = float(rospy.get_param("~pre_hover", 2.0))
        self.post_hover_s = float(rospy.get_param("~post_hover", 10.0))
        self.max_initial_speed = float(rospy.get_param("~max_initial_speed", 0.15))
        self.max_odom_age = float(rospy.get_param("~max_odom_age", 0.5))
        self.startup_timeout_s = float(rospy.get_param("~startup_timeout", 15.0))
        self.odom_topic = rospy.get_param("~odom_topic", "/dragon/uav/cog/odom")
        self.state_topic = rospy.get_param("~state_topic", "/dragon/flight_state")
        self.nav_topic = rospy.get_param("~nav_topic", "/dragon/uav/nav")

        if not rospy.get_param("/use_sim_time", False):
            raise RuntimeError("/use_sim_time is false: only Gazebo simulation is supported")
        numbers = (
            self.distance_x, self.lateral_height, self.duration, self.rate_hz,
            self.pre_hover_s, self.post_hover_s, self.max_initial_speed,
            self.max_odom_age, self.startup_timeout_s,
        )
        if not all(math.isfinite(v) for v in numbers):
            raise ValueError("All numeric parameters must be finite")
        if (self.duration <= 0.0 or self.rate_hz <= 0.0 or
                self.pre_hover_s < 0.0 or self.post_hover_s < 0.0 or
                self.max_initial_speed <= 0.0 or self.max_odom_age <= 0.0 or
                self.startup_timeout_s <= 0.0):
            raise ValueError("Invalid time, rate or safety threshold")

        self.latest_odom = None
        self.latest_odom_received = None
        self.flight_state = None

        self.nav_pub = rospy.Publisher(self.nav_topic, FlightNav, queue_size=1)
        self.odom_sub = rospy.Subscriber(
            self.odom_topic, Odometry, self._odom_cb, queue_size=1)
        self.state_sub = rospy.Subscriber(
            self.state_topic, UInt8, self._state_cb, queue_size=1)

    def _odom_cb(self, msg):
        self.latest_odom = msg
        self.latest_odom_received = rospy.Time.now()

    def _state_cb(self, msg):
        self.flight_state = int(msg.data)

    def _check_hover(self):
        if self.flight_state != HOVER_STATE:
            raise RuntimeError(
                "Not in HOVER_STATE (=5); actual state: {}".format(self.flight_state))

    def _get_fresh_odom(self):
        if self.latest_odom is None or self.latest_odom_received is None:
            raise RuntimeError("No CoG odometry received")
        age = (rospy.Time.now() - self.latest_odom_received).to_sec()
        if age < 0.0 or age > self.max_odom_age:
            raise RuntimeError("Stale CoG odometry ({:.3f} s)".format(age))
        return self.latest_odom

    @staticmethod
    def _pose(odom):
        p = odom.pose.pose.position
        return (p.x, p.y, p.z)

    @staticmethod
    def _speed_magnitude(odom):
        # Velocity norm is invariant under a rotation of the odometry twist frame.
        v = odom.twist.twist.linear
        return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

    def _wait_for_ready(self):
        # Wall time allows a timeout even if Gazebo has not started its /clock.
        deadline = time.monotonic() + self.startup_timeout_s
        while not rospy.is_shutdown():
            ready = (
                self.flight_state == HOVER_STATE and
                self.latest_odom is not None and
                self.nav_pub.get_num_connections() > 0 and
                rospy.Time.now().to_sec() > 0.0
            )
            if ready:
                try:
                    self._get_fresh_odom()
                    return
                except RuntimeError:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "Startup timeout: check Gazebo /clock, HOVER_STATE, "
                    "CoG odom and navigation topic")
            time.sleep(0.05)
        raise RuntimeError("ROS shutdown")

    def _publish_nav(self, pos, vel):
        msg = FlightNav()
        msg.header.stamp = rospy.Time.now()
        msg.control_frame = FlightNav.WORLD_FRAME
        msg.target = FlightNav.COG
        msg.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        msg.pos_z_nav_mode = FlightNav.POS_MODE
        msg.yaw_nav_mode = FlightNav.NO_NAVIGATION
        msg.target_pos_x, msg.target_pos_y, msg.target_pos_z = pos
        msg.target_vel_x, msg.target_vel_y, msg.target_vel_z = vel
        self.nav_pub.publish(msg)

    def _run_segment(self, seconds, reference_fn):
        """Send reference repeatedly for a ROS-time interval."""
        start_time = rospy.Time.now().to_sec()
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            self._check_hover()
            now = rospy.Time.now().to_sec()
            elapsed = now - start_time
            if elapsed < 0.0:
                raise RuntimeError("ROS simulation time jumped backwards")
            if elapsed >= seconds:
                break
            self._get_fresh_odom()
            pos, vel = reference_fn(elapsed)
            self._publish_nav(pos, vel)
            rate.sleep()

    def run(self):
        self._wait_for_ready()
        first_odom = self._get_fresh_odom()
        if self._speed_magnitude(first_odom) > self.max_initial_speed:
            raise RuntimeError("CoG speed too high; wait for stable hovering")

        zero_vel = (0.0, 0.0, 0.0)
        first_pos = self._pose(first_odom)
        rospy.loginfo("Pre-hover %.1f s at %s", self.pre_hover_s, first_pos)
        self._run_segment(
            self.pre_hover_s, lambda _: (first_pos, zero_vel))

        settled_odom = self._get_fresh_odom()
        if self._speed_magnitude(settled_odom) > self.max_initial_speed:
            raise RuntimeError("CoG speed too high after pre-hover")
        start_xyz = self._pose(settled_odom)
        rospy.loginfo(
            "Starting parabola: start=%s, distance_x=%.3f m, "
            "lateral_height=%.3f m, duration=%.2f s, rate=%.1f Hz",
            start_xyz, self.distance_x, self.lateral_height,
            self.duration, self.rate_hz)
        rospy.loginfo("Trajectory start ROS time: %.9f", rospy.Time.now().to_sec())

        self._run_segment(
            self.duration,
            lambda t: parabola_reference(
                t, start_xyz, self.distance_x, self.lateral_height, self.duration))
        final_pos, final_vel = parabola_reference(
            self.duration, start_xyz,
            self.distance_x, self.lateral_height, self.duration)
        self._publish_nav(final_pos, final_vel)
        rospy.loginfo("Trajectory completed; holding endpoint for %.1f s", self.post_hover_s)

        self._run_segment(
            self.post_hover_s, lambda _: (final_pos, zero_vel))
        self._publish_nav(final_pos, zero_vel)
        rospy.loginfo("Complete: last requested CoG position = %s", final_pos)


def main():
    rospy.init_node("dragon_parabolic_trajectory")
    node = None
    try:
        node = ParabolicTrajectoryNode()
        node.run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        rospy.logwarn("Trajectory interrupted")
        if node is not None and node.flight_state == HOVER_STATE and node.latest_odom is not None:
            try:
                node._publish_nav(node._pose(node.latest_odom), (0.0, 0.0, 0.0))
            except Exception as exc:
                rospy.logwarn("Could not publish hold command: %s", exc)
    except (RuntimeError, ValueError) as exc:
        rospy.logerr("Trajectory aborted: %s", exc)
        if node is not None and node.flight_state == HOVER_STATE and node.latest_odom is not None:
            try:
                node._publish_nav(node._pose(node.latest_odom), (0.0, 0.0, 0.0))
            except Exception as hold_exc:
                rospy.logwarn("Could not publish hold command: %s", hold_exc)


if __name__ == "__main__":
    main()
