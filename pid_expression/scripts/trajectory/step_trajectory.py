#!/usr/bin/env python3
"""Gazebo上でDRAGONのCoGにX方向のステップ状位置指令を送るROSノード"""

import time
from bisect import bisect_right

import rospy
from aerial_robot_msgs.msg import FlightNav
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8

HOVER_STATE = 5

#[軌道開始からの経過時間(s), 開始位置からのX方向変位(m)]
DEFAULT_WAYPOINTS = [
    [0.0, 0.0],
    [2.0, 0.2],
    [4.0, 1.5],
    [6.0, 2.0],
    [8.0, 1.7],
    [10.0, 1.5],
    [12.0, 1.5],
    [16.0, 1.1],
]

def step_reference(elapsed, start_xyz, waypoints):
    """経過時間に対応する目標位置・目標速度を返す(WORLD_FRAME)
    elapsed: 軌道開始からの開始時間[s]
    start_xyz: 開始時のCoG位置[m]
    waypoints: (時刻, X方向相対変位)のリスト
"""
    times = [t for t, _ in waypoints]
    index = bisect_right(times, elapsed) - 1
    relative_x = waypoints[index][1]

    x0, y0, z0 = start_xyz
    pos = (x0 + relative_x, y0, z0)

    vel = (0.0, 0.0, 0.0)
    return pos, vel

class StepTrajectoryNode:
    def __init__(self):
        # 実験条件の設定
        self.waypoints = DEFAULT_WAYPOINTS
        self.duration = self.waypoints[-1][0]
        self.rate_hz = 40.0
        self.pre_hover_s = 1.0
        self.post_hover_s = 5.0
        self.max_odom_age = 0.5
        self.startup_timeout_s = 15.0

        # Gazeboのシミュレーション時刻を使用しているか確認
        if not rospy.get_param("/use_sim_time", False):
            raise RuntimeError("Simulation time is not enabled")

        # 受信した最新の機体情報を保存する変数
        self.latest_odom = None
        self.latest_odom_received = None
        self.flight_state = None

        # 最後に送信した目標値を保存する変数
        self.last_reference = None

        # Publisherの設定
        self.nav_pub = rospy.Publisher(
            "/dragon/uav/nav", FlightNav, queue_size=1)

        # Subscriberの設定
        self.odom_sub = rospy.Subscriber(
            "/dragon/uav/cog/odom", Odometry, self._odom_cb, queue_size=1)

        self.state_sub = rospy.Subscriber(
            "/dragon/flight_state", UInt8, self._state_cb, queue_size=1)

    def _odom_cb(self,msg):
        """最新のOdometryとその受信時刻を保存する"""
        self.latest_odom = msg
        self.latest_odom_received = rospy.Time.now()

    def _state_cb(self, msg):
        """最新の飛行状態を保存する"""
        self.flight_state = msg.data

    def _check_hover(self):
        """ホバリング状態であることを確認する"""
        if self.flight_state != HOVER_STATE:
            raise RuntimeError("DRAGON is not in HOVER_STATE")

    def _get_fresh_odom(self):
        """最新の有効なOdometryを取得する"""
        if self.latest_odom is None:
            raise RuntimeError("No odometry received")

        # 最後にOdometryを受信してからの経過時間
        age = (rospy.Time.now() - self.latest_odom_received).to_sec()

        if age < 0.0 or age > self.max_odom_age:
            raise RuntimeError("Odometry is stale")

        return self.latest_odom

    def _pose(self, odom):
        """OdometryからCoGの位置を取得する"""
        p = odom.pose.pose.position
        return (p.x, p.y, p.z)

    def _wait_for_ready(self):
        """軌道生成を開始できる状態になるまで待機する"""
        # 実時間を使用して待機時間の上限を設定
        deadline = time.monotonic() + self.startup_timeout_s

        while not rospy.is_shutdown():
            # 飛行状態、Odometry、通信接続、ROS時刻を確認
            if (self.flight_state == HOVER_STATE
                and self.latest_odom is not None
                and self.nav_pub.get_num_connections() > 0
                and rospy.Time.now().to_sec() > 0.0):

                try:
                    self._get_fresh_odom()
                    return
                except RuntimeError:
                    pass

            if time.monotonic() >= deadline:
                raise RuntimeError("Startup timeout")

            time.sleep(0.05)

        raise rospy.ROSInterruptException("ROS shutdown")

    def _publish_nav(self, pos, vel):
        """FlightNavメッセージを作成してPublishする"""
        msg = FlightNav()
        msg.header.stamp = rospy.Time.now()

        # 座標系と制御対象の設定
        msg.control_frame = FlightNav.WORLD_FRAME
        msg.target = FlightNav.COG

        msg.pos_xy_nav_mode = FlightNav.POS_VEL_MODE
        msg.pos_z_nav_mode = FlightNav.POS_MODE
        msg.yaw_nav_mode = FlightNav.NO_NAVIGATION

        # 目標位置・目標速度の設定
        msg.target_pos_x, msg.target_pos_y, msg.target_pos_z = pos
        msg.target_vel_x, msg.target_vel_y, msg.target_vel_z = vel

        self.nav_pub.publish(msg)

    def _publish_if_changed(self, pos, vel):
        """目標値が変化した場合にのみPublishする"""
        reference = (pos, vel)

        # 前回送信した目標値と同じ場合は何もしない
        if reference == self.last_reference:
            return

        self._publish_nav(pos, vel)

        # 今回送信した目標値を保存
        self.last_reference = reference

        rospy.loginfo("New target: %s", pos)

    def _run_segment(self, seconds, start_xyz=None):
        """指定時間だけ状態監視・目標値の更新を行う"""
        start_time = rospy.Time.now()
        rate = rospy.Rate(self.rate_hz)

        if start_xyz is not None:
            rospy.loginfo("Trajectory start ROS time: %.9f", start_time.to_sec())

        while not rospy.is_shutdown():

            # 飛行状態とOdometryを確認
            self._check_hover()
            self._get_fresh_odom()

            # この区間の開始からの経過時間
            elapsed = (rospy.Time.now() - start_time).to_sec()

            # シミュレーション時刻の巻き戻りを検出：
            if elapsed < 0.0:
                raise RuntimeError("ROS time jumped backwards")

            # 指定時間に達したらループを終了
            if elapsed >= seconds:
                return

            # 軌道実行中のみ目標値を実行する
            if start_xyz is not None:
                pos, vel = step_reference(
                    elapsed, start_xyz, self.waypoints)

                self._publish_if_changed(pos, vel)

            rate.sleep()

        raise rospy.ROSInterruptException("ROS shutdown")

    def run(self):
        """実験全体の実行"""

        # 1. 軌道生成を開始できる状態になるまで待機
        self._wait_for_ready()

        odom = self._get_fresh_odom()

        zero_vel = (0.0, 0.0, 0.0)

        # 2. 事前ホバリング
        # 現在位置を一度だけ指令する
        first_pos = self._pose(odom)
        self._publish_if_changed(first_pos, zero_vel)
        rospy.loginfo("Pre-hover")

        # 状態監視のみ行う
        self._run_segment(self.pre_hover_s)

        # 3. 軌道開始時のCoG位置を取得
        odom = self._get_fresh_odom()
        start_xyz = first_pos

        # 4. ステップ状の目標軌道を実行
        rospy.loginfo("Start step trajectory")

        self._run_segment(self.duration, start_xyz)

        # 5. 最終Waypointの目標値を送信
        # _run_segmentは最終時刻に達すると終了するため、最後の目標値はここで送信する
        self._check_hover()
        self._get_fresh_odom()

        final_pos, final_vel = step_reference(self.duration, start_xyz, self.waypoints)

        self._publish_if_changed(final_pos, final_vel)

        # 6. 事後ホバリング
        rospy.loginfo("Post-hover")
        self._run_segment(self.post_hover_s)
        rospy.loginfo("Trajectory completed")

    def hold_current_position(self):
        """異常終了時に現在位置の保持を試みる"""
        if rospy.is_shutdown() or self.flight_state != HOVER_STATE:
            return

        try:
            odom = self._get_fresh_odom()
            pos = self._pose(odom)
            self._publish_nav(pos, (0.0, 0.0, 0.0))

        except Exception as exc:
            rospy.logwarn("Hold command failed: %s", exc)


def main():
    rospy.init_node("dragon_step_trajectory")
    node = None
    try:
        node = StepTrajectoryNode()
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
