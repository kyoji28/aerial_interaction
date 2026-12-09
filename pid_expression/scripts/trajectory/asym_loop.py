#!/usr/bin/env python3
"""Gazebo上でDRAGONにCoGに非対称なループ状の軌道を送るROSノード"""

import math
import time
import rospy
from aerial_robot_msgs.msg import FlightNav
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8

# 実験条件（時間はシミュレーション時刻、軌道待ち時間のみ実時間）
HOVER_STATE = 5
WAYPOINT_INTERVAL = 2.0
POSITION_ERROR_WARN = 0.8
RATE_HZ = 40.0
PRE_HOVER_S = 1.0
POST_HOVER_S = 5.0
MAX_ODOM_AGE = 0.5
STARTUP_TIMEOUT_S = 15.0

WAYPOINTS = [
    (0.000, 0.000),
    (0.200, 0.000),
    (0.825, 0.125),
    (1.450, 0.250),
    (1.625, 0.725),
    (1.800, 1.200),
    (1.375, 1.350),
    (0.950, 1.500),
    (0.350, 0.900),
    (0.350, 0.900),
    (0.175, 0.450),
    (0.000, 0.000),
    ]

def step_reference(index, start_xyz, waypoints):
    """相対XY座標をWORLD_FRAME上のCoG目標位置に変換する"""
    dx, dy = waypoints[index]
    x0, y0, z0 = start_xyz
    return (x0 + dx, y0 + dy, z0)

class StepTrajectory2DNode:
    def __init__(self):
        if not rospy.get_param("/use_sim_time", False):
            raise RuntimeError("Simulation time is not enabled")
        self.duration = (len(WAYPOINTS) - 1) * WAYPOINT_INTERVAL

        self.odom_sample = None
        self.flight_state = None
        self.last_target = None

        self.nav_pub = rospy.Publisher("/dragon/uav/nav", FlightNav, queue_size=1)
        self.odom_sub = rospy.Subscriber("/dragon/uav/cog/odom", Odometry, self._odom_cb, queue_size=1)
        self.state_sub = rospy.Subscriber("/dragon/flight_state", UInt8, self._state_cb, queue_size=1)

    def _odom_cb(self, msg):
        self.odom_sample = (msg, rospy.Time.now())

    def _state_cb(self, msg):
        self.flight_state = msg.data

    def _get_position(self):
        """ホバリング状態とOdometryの鮮度を確認し、現在のCoG位置を返す"""
        if self.flight_state != HOVER_STATE:
            raise RuntimeError("DRAGON is not in HOVER_STATE")
        sample = self.odom_sample
        if sample is None:
            raise RuntimeError("No odometry received")

        odom, received = sample

        age = (rospy.Time.now() - received).to_sec()
        if not 0.0 <= age <= MAX_ODOM_AGE:
            raise RuntimeError("Odometry is stale")

        p = odom.pose.pose.position
        pos = (p.x, p.y, p.z)
        if not all(math.isfinite(value) for value in pos):
            raise RuntimeError("Invalid CoG position")
        return pos

    def _wait_for_ready(self):
        """ROS時刻、Publisherの接続、機体状態が有効になるまで待つ"""
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while not rospy.is_shutdown():
            if rospy.Time.now().to_sec() > 0.0 and self.nav_pub.get_num_connections() > 0:
                try:
                    return self._get_position()
                except RuntimeError:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError("Startup timeout")
            time.sleep(0.05)
        raise rospy.ROSInterruptException("ROS shutdown")

    def _publish_target(self, pos, force=False):
        """新しい目標位置を送信する"""
        if not force and pos == self.last_target:
            return

        msg = FlightNav()
        msg.header.stamp = rospy.Time.now()
        msg.control_frame = FlightNav.WORLD_FRAME
        msg.target = FlightNav.COG
        msg.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        msg.pos_z_nav_mode = FlightNav.POS_MODE
        msg.yaw_nav_mode = FlightNav.NO_NAVIGATION
        msg.target_pos_x, msg.target_pos_y, msg.target_pos_z = pos
        msg.target_vel_x = msg.target_vel_y = msg.target_vel_z = 0.0

        self.nav_pub.publish(msg)
        self.last_target = pos
        rospy.loginfo("New target: %s", pos)

    def _run_segment(self, seconds, start_xyz=None):
        """指定時間だけ状態を監視し、軌道区間では目標位置も更新する"""
        start_time = rospy.Time.now()
        rate = rospy.Rate(RATE_HZ)
        previous_elapsed = 0.0
        previous_index = -1

        if start_xyz is not None:
            rospy.loginfo("Trajectory start ROS time: %.9f", start_time.to_sec())

        while not rospy.is_shutdown():
            current_pos = self._get_position()
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed < previous_elapsed:
                raise RuntimeError("ROS time jumped backwards")
            previous_elapsed = elapsed

            if start_xyz is not None:
                index = min(int(elapsed / WAYPOINT_INTERVAL), len(WAYPOINTS) - 1)

                if index != previous_index:
                    target = step_reference(index, start_xyz, WAYPOINTS)
                    if target != self.last_target:
                        ex = abs(target[0] - current_pos[0])
                        ey = abs(target[1] - current_pos[1])
                        if max(ex, ey) >= POSITION_ERROR_WARN:
                            rospy.logwarn("Target error >= %.3f m: ex=%.3f, ey=%.3f",
                                          POSITION_ERROR_WARN, ex, ey)
                        self._publish_target(target)
                    previous_index = index
            if elapsed >= seconds:
                return
            rate.sleep()
        raise rospy.ROSInterruptException("ROS shutdown")

    def run(self):
        start_xyz = self._wait_for_ready()
        self._publish_target(start_xyz)
        rospy.loginfo("Pre-hover")
        self._run_segment(PRE_HOVER_S)

        rospy.loginfo("Start 2D step trajectory D")
        self._run_segment(self.duration, start_xyz)

        rospy.loginfo("Post-hover")
        self._run_segment(POST_HOVER_S)
        rospy.loginfo("Trajectory completed")

    def hold_current_position(self):
        if rospy.is_shutdown():
            return
        try:
            self._publish_target(self._get_position(), force=True)
        except Exception as exc:
            rospy.logwarn("Hold command failed: %s", exc)

def main():
    rospy.init_node("dragon_step_trajectory_2d")
    node = None
    try:
        node = StepTrajectory2DNode()
        node.run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        rospy.logwarn("Trajectory interrupted")
        if node is not None:
            node.hold_current_position()
    except RuntimeError as exc:
        rospy.logerr("Trajectory aborted: %s", exc)
        if node is not None:
            node.hold_current_position()

if __name__ == "__main__":
    main()
