#!/usr/bin/env python3
"""Gazebo上でDRAGONのCoGに3次元のステップ位置指令を送る。"""

import math
import time

import rospy
from aerial_robot_msgs.msg import FlightNav
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8

# 実験条件：時間はシミュレーション時刻（起動待ちだけ実時間）
WAYPOINT_INTERVAL = 2.0  # 指令間隔 [s]
MAX_STEP = 0.8           # 各軸の隣接目標位置差の上限 [m]（未満）
POSITION_ERROR_WARN = 0.8  # 実際の位置偏差の警告閾値 [m]
PRE_HOVER_S = 1.0
POST_HOVER_S = 5.0
RATE_HZ = 40.0
HOVER_STATE = 5
MAX_ODOM_AGE = 0.5
STARTUP_TIMEOUT_S = 15.0

# 開始時のCoG位置からの相対変位 (dx, dy, dz) [m]
# 時刻 = リストの番号 × WAYPOINT_INTERVAL
WAYPOINTS = [
    (0.000, 0.000, 0.000),  #  0 s: 開始位置
    (0.200, 0.000, 0.150),  #  2 s: 移動開始
    (0.825, 0.125, 0.450),  #  4 s: 加速方向の変化
    (1.450, 0.250, 0.700),  #  6 s: 上昇
    (1.625, 0.725, 0.800),  #  8 s: 最高高度
    (1.800, 1.200, 0.550),  # 10 s: 下降開始
    (1.375, 1.350, 0.250),  # 12 s: 下降
    (0.950, 1.500, 0.100),  # 14 s: 方向転換
    (0.350, 0.900, 0.400),  # 16 s: 目標保持開始
    (0.350, 0.900, 0.400),  # 18 s: 目標保持
    (0.175, 0.450, 0.200),  # 20 s: 再始動
    (0.000, 0.000, 0.000),  # 22 s: 開始位置に復帰
]


def validate_waypoints():
    """編集後も各軸の隣接目標位置差が0.8 m未満か確認する。"""
    if not WAYPOINTS or WAYPOINTS[0] != (0.0, 0.0, 0.0):
        raise RuntimeError("First waypoint must be (0, 0, 0)")
    if any(len(p) != 3 or not all(map(math.isfinite, p)) for p in WAYPOINTS):
        raise RuntimeError("Invalid waypoint")
    if not math.isfinite(WAYPOINT_INTERVAL) or WAYPOINT_INTERVAL <= 0:
        raise RuntimeError("Invalid waypoint interval")
    for i, (a, b) in enumerate(zip(WAYPOINTS, WAYPOINTS[1:]), 1):
        if any(abs(x - y) >= MAX_STEP for x, y in zip(a, b)):
            raise RuntimeError(f"Waypoint {i}: step must be < {MAX_STEP} m on each axis")


class StepTrajectory3DNode:
    def __init__(self):
        # シミュレーション専用。実機での誤実行を抑える。
        if not rospy.get_param("/use_sim_time", False):
            raise RuntimeError("Simulation time is not enabled")
        validate_waypoints()
        self.odom_sample = None
        self.flight_state = None
        self.last_target = None
        self.nav_pub = rospy.Publisher("/dragon/uav/nav", FlightNav, queue_size=1)
        self.odom_sub = rospy.Subscriber("/dragon/uav/cog/odom", Odometry, self.odom_cb, queue_size=1)
        self.state_sub = rospy.Subscriber("/dragon/flight_state", UInt8, self.state_cb, queue_size=1)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.odom_sample = ((p.x, p.y, p.z), rospy.Time.now())

    def state_cb(self, msg):
        self.flight_state = msg.data

    def get_position(self):
        """ホバリング状態とOdometryの鮮度を確認して現在位置を返す。"""
        if self.flight_state != HOVER_STATE or self.odom_sample is None:
            raise RuntimeError("DRAGON is not ready to hover or odometry is missing")
        pos, received = self.odom_sample
        age = (rospy.Time.now() - received).to_sec()
        if not 0 <= age <= MAX_ODOM_AGE or not all(map(math.isfinite, pos)):
            raise RuntimeError("Odometry is stale or invalid")
        return pos

    def wait_for_ready(self):
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while not rospy.is_shutdown():
            if rospy.Time.now().to_sec() > 0 and self.nav_pub.get_num_connections() > 0:
                try:
                    return self.get_position()
                except RuntimeError:
                    pass
            if time.monotonic() >= deadline:
                raise RuntimeError("Startup timeout")
            time.sleep(0.05)
        raise rospy.ROSInterruptException("ROS shutdown")

    def publish_target(self, pos, force=False):
        # XYはasym_loop.py、Zはz_sine_step.pyと同じ指令モード。
        # ゼロ次ホールド：目標位置だけを切り替え、目標速度は常にゼロ。
        if not force and pos == self.last_target:
            return
        msg = FlightNav()
        msg.header.stamp = rospy.Time.now()
        msg.control_frame = FlightNav.WORLD_FRAME
        msg.target = FlightNav.COG
        msg.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        msg.pos_z_nav_mode = FlightNav.POS_VEL_MODE
        msg.yaw_nav_mode = FlightNav.NO_NAVIGATION
        msg.target_pos_x, msg.target_pos_y, msg.target_pos_z = pos
        msg.target_vel_x = msg.target_vel_y = msg.target_vel_z = 0.0
        self.nav_pub.publish(msg)
        self.last_target = pos
        rospy.loginfo("New target: %s", pos)

    def run_segment(self, seconds, origin=None):
        """指定時間だけ監視する。origin指定時はWaypointを順に送る。"""
        start = rospy.Time.now()
        rate = rospy.Rate(RATE_HZ)
        previous_elapsed = 0.0
        previous_index = -1
        while not rospy.is_shutdown():
            current = self.get_position()
            elapsed = (rospy.Time.now() - start).to_sec()
            if elapsed < previous_elapsed:
                raise RuntimeError("ROS time jumped backwards")
            previous_elapsed = elapsed

            if origin is not None:
                # 経過時間からWaypoint番号を求める。飛ばした場合は中断する。
                index = min(int(elapsed / WAYPOINT_INTERVAL), len(WAYPOINTS) - 1)
                if index > previous_index + 1:
                    raise RuntimeError("Waypoint skipped")
                if index != previous_index:
                    target = tuple(a + b for a, b in zip(origin, WAYPOINTS[index]))
                    if target != self.last_target:
                        # 目標間の変位制限と実際の追従誤差は別。比較のため指令時刻は変えない。
                        error = tuple(abs(a - b) for a, b in zip(target, current))
                        if max(error) >= POSITION_ERROR_WARN:
                            rospy.logwarn("Position error >= %.3f m: %s", POSITION_ERROR_WARN, error)
                        self.publish_target(target)
                    previous_index = index
            if elapsed >= seconds:
                return
            rate.sleep()
        raise rospy.ROSInterruptException("ROS shutdown")

    def run(self):
        origin = self.wait_for_ready()
        self.publish_target(origin)
        self.run_segment(PRE_HOVER_S)
        rospy.loginfo("Start 3D step trajectory")
        self.run_segment((len(WAYPOINTS) - 1) * WAYPOINT_INTERVAL, origin)
        self.run_segment(POST_HOVER_S)
        rospy.loginfo("Trajectory completed")

    def hold_current_position(self):
        # 異常終了時、状態が有効なら現在位置での保持指令を試みる。
        if not rospy.is_shutdown():
            try:
                self.publish_target(self.get_position(), force=True)
            except Exception as exc:
                rospy.logwarn("Hold command failed: %s", exc)


def main():
    rospy.init_node("dragon_step_trajectory_3d")
    node = None
    try:
        node = StepTrajectory3DNode()
        node.run()
    except (rospy.ROSInterruptException, KeyboardInterrupt, RuntimeError) as exc:
        rospy.logwarn("Trajectory interrupted: %s", exc)
        if node is not None:
            node.hold_current_position()


if __name__ == "__main__":
    main()
