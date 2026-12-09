#!/usr/bin/env python3
"""Gazebo上でDRAGONのCoGに正弦波状のz方向ステップ位置指令を送るROSノード"""

import math
import time

import rospy
from aerial_robot_msgs.msg import FlightNav
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8

# 軌道の設定
AMPLITUDE = 0.4
PERIOD = 8.0
CYCLES = 3
WAYPOINT_INTERVAL = 1.0

# 実験条件
HOVER_STATE = 5
RATE_HZ = 40.0
PRE_HOVER_S = 1.0
POST_HOVER_S = 5.0
MAX_ODOM_AGE = 0.5
STARTUP_TIMEOUT_S = 15.0

def calculate_target_z(elapsed, start_z):
    # ① 現在のWaypoint番号を求める
    index = math.floor(elapsed / WAYPOINT_INTERVAL)
    # ② 計算に使用する時刻を求める
    t = index * WAYPOINT_INTERVAL
    # ③ 余弦波の式から相対変位を求める
    dz = AMPLITUDE * (1 - math.cos(2 * math.pi * t / PERIOD))
    # ④ 開始高度を加えて目標高度を求める
    target_z = start_z + dz
    # ⑤ 目標高度をreturnする
    return target_z

class ZSineNode:
    def __init__(self):
        if not rospy.get_param("/use_sim_time", False):
            raise RuntimeError("Simulation time is not enabled")
        self.nav_pub = rospy.Publisher("/dragon/uav/nav", FlightNav, queue_size=1)
        self.odom_sample = None
        self.odom_sub = rospy.Subscriber("/dragon/uav/cog/odom", Odometry, self.odom_cb, queue_size=1)
        self.flight_state = None
        self.state_sub = rospy.Subscriber("/dragon/flight_state", UInt8, self.state_cb, queue_size=1)

    def publish_target(self, target_x, target_y, target_z):
        msg = FlightNav()
        msg.header.stamp = rospy.Time.now()
        msg.control_frame = FlightNav.WORLD_FRAME
        msg.target = FlightNav.COG
        msg.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        msg.pos_z_nav_mode = FlightNav.POS_VEL_MODE
        msg.yaw_nav_mode = FlightNav.NO_NAVIGATION
        msg.target_pos_x = target_x
        msg.target_pos_y = target_y
        msg.target_pos_z = target_z
        msg.target_vel_x = 0.0
        msg.target_vel_y = 0.0
        msg.target_vel_z = 0.0
        self.nav_pub.publish(msg)

    def odom_cb(self, msg):
        pos = msg.pose.pose.position
        current_xyz = (pos.x, pos.y, pos.z)
        received_time = rospy.Time.now()
        self.odom_sample = (current_xyz, received_time)

    def state_cb(self, msg):
        self.flight_state = msg.data

    def get_position(self):
        if self.flight_state != HOVER_STATE:
            raise RuntimeError("DRAGON is not in HOVER_STATE")

        sample = self.odom_sample

        if sample is None:
            raise RuntimeError("No odometry received")

        current_xyz, received_time = sample

        age = (rospy.Time.now() - received_time).to_sec()
        if not 0 <= age <= MAX_ODOM_AGE:
            raise RuntimeError("Odometry is stale")

        if not all(math.isfinite(value) for value in current_xyz):
            raise RuntimeError("Invalid CoG position")

        return current_xyz

    def wait_for_ready(self):
        # ① タイムアウト時刻を設定する
        deadline = time.monotonic() + STARTUP_TIMEOUT_S

        # ② ROSが終了していない間、繰り返し処理する
        while not rospy.is_shutdown():
            # ③ ROS時刻が有効か確認する
            if rospy.Time.now().to_sec() > 0 and self.nav_pub.get_num_connections() > 0:
                try:
                    return self.get_position()
                except RuntimeError:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError("Startup timeout")

            time.sleep(0.05)

        raise rospy.ROSInterruptException("ROS shutdown")

    def hover(self, seconds):
        start_time = rospy.Time.now()

        rate = rospy.Rate(RATE_HZ)
        previous_elapsed = 0.0
        while not rospy.is_shutdown():
            self.get_position()
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed < previous_elapsed:
                raise RuntimeError("ROS time jumped backwards")
            previous_elapsed = elapsed
            if elapsed >= seconds:
                return
            rate.sleep()
        raise rospy.ROSInterruptException("ROS shutdown")

    def execute_trajectory(self, start_xyz):
        start_x, start_y, start_z = start_xyz
        duration = PERIOD * CYCLES

        start_time = rospy.Time.now()
        rate = rospy.Rate(RATE_HZ)
        previous_elapsed = 0.0
        previous_index = -1

        while not rospy.is_shutdown():
            self.get_position()
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed < previous_elapsed:
                raise RuntimeError("ROS time jumped backwards")
            previous_elapsed = elapsed

            reference_time = min(elapsed, duration)
            index = math.floor(reference_time / WAYPOINT_INTERVAL)

            if index > previous_index + 1:
                raise RuntimeError("Waypoint skipped")

            if index != previous_index:
                target_x = start_x
                target_y = start_y
                target_z = calculate_target_z(reference_time, start_z)

                self.publish_target(target_x, target_y, target_z)

                previous_index = index

            if elapsed >= duration:
                return
            rate.sleep()
        raise rospy.ROSInterruptException("ROS shutdown")

    def run(self):
        start_xyz = self.wait_for_ready()
        start_x, start_y, start_z = start_xyz
        
        self.publish_target(start_x, start_y, start_z)

        self.hover(PRE_HOVER_S)

        self.execute_trajectory(start_xyz)

        self.hover(POST_HOVER_S)


def main():
    rospy.init_node("z_sine_step")

    try:
        node = ZSineNode()
        node.run()
        rospy.loginfo("Trajectory completed")

    except (rospy.ROSInterruptException, KeyboardInterrupt):
        rospy.logwarn("Trajectory interrupted")

    except RuntimeError as exc:
        rospy.logerr("Trajectory aborted: %s", exc)

if __name__ == "__main__":
    main()
