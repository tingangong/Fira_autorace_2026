#!/usr/bin/env python3
"""
mission_controller_lane_traffic.py
====================================
任務控制器 — 紅綠燈 + 巡線 + 路口 + 避障 + 停車

狀態機:
  TRAFFIC_LIGHT       -> 等綠燈
  LANE_FOLLOW         -> 巡線 (偵測岔路/停車標誌 + LiDAR 障礙物)
  INTERSECTION_WAIT   -> 路口等左右標誌
  INTERSECTION_DRIVE  -> 路口偏移巡線
  INTERSECTION_RETURN -> 恢復正常巡線

  OBSTACLE_*          -> 避障動作序列

  PARKING_APPROACH    -> 停車: 偏左巡黃線進入停車區
  PARKING_DETECT      -> 停車: 用 LiDAR 判斷左右哪格空
  PARKING_TURN_IN     -> 停車: 原地轉 90° 朝向空格
  PARKING_FORWARD     -> 停車: 前進進入停車格
  PARKING_STOP        -> 停車: 停止 1 秒
  PARKING_REVERSE     -> 停車: 倒車退出停車格
  PARKING_TURN_OUT    -> 停車: 原地轉 90° 回車道方向
  PARKING_EXIT        -> 停車: 偏左巡黃線出關卡

  FINISHED            -> 停車

LiDAR 配置 (RPLIDAR A1):
  ranges[0]   = 正後方 (-179°)
  ranges[n/2] = 正前方 (0°)
  ranges[n/4] = 正右方 (-90°)
  ranges[3n/4]= 正左方 (+90°)
"""

from enum import IntEnum
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import UInt8, Float64
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan


class MissionState(IntEnum):
    IDLE = 0
    TRAFFIC_LIGHT = 1
    LANE_FOLLOW = 2
    INTERSECTION_WAIT = 3
    INTERSECTION_DRIVE = 4
    INTERSECTION_RETURN = 5
    OBSTACLE_TURN1 = 10
    OBSTACLE_FORWARD = 11
    OBSTACLE_TURN2 = 12
    OBSTACLE_FORWARD2 = 13
    OBSTACLE_TURN3 = 14
    PARKING_APPROACH = 20      # 偏左巡黃線進入停車區
    PARKING_DETECT = 21        # 用 LiDAR 判斷左右哪格空
    PARKING_TURN_IN = 22       # 原地轉 90° 朝向空格
    PARKING_FORWARD = 23       # 前進進入停車格
    PARKING_STOP = 24          # 停止 1 秒
    PARKING_REVERSE = 25       # 倒車退出停車格
    PARKING_TURN_OUT = 26      # 原地轉 90° 回車道方向
    PARKING_EXIT = 27          # 偏左巡黃線出關卡
    FINISHED = 99


# 紅綠燈
TRAFFIC_GREEN = 3

# 路口標誌
SIGN_INTERSECTION = 1
SIGN_LEFT = 2
SIGN_RIGHT = 3

# 停車標誌 (/detect/parking_sign, 值=1 代表偵測到)
SIGN_PARKING_DETECTED = 1

# 防止 sign 亂認的最低停留時間
MIN_LANE_FOLLOW_TIME = 5.0


class MissionControllerLaneTraffic(Node):

    def __init__(self):
        super().__init__('mission_controller_lane_traffic')

        # ---------- 巡線參數 ----------
        self.declare_parameter('lane_follow_max_vel', 0.10)
        self.declare_parameter('image_center', 500.0)
        self.declare_parameter('kp_angular', 0.0020)

        # ---------- 路口偏移巡線參數 ----------
        self.declare_parameter('intersection_offset', 150.0)
        self.declare_parameter('intersection_drive_seconds', 5.0)
        self.declare_parameter('intersection_return_seconds', 3.0)

        # ---------- 避障參數 ----------
        self.declare_parameter('obstacle_distance', 0.30)
        self.declare_parameter('obstacle_turn_speed', 1.5)
        self.declare_parameter('obstacle_turn_duration', 1.05)
        self.declare_parameter('obstacle_forward_speed', 0.10)
        self.declare_parameter('obstacle_forward_duration', 1.5)
        self.declare_parameter('obstacle_forward2_duration', 1.5)
        self.declare_parameter('obstacle_count_max', 3)

        # ---------- 停車參數 ----------
        self.declare_parameter('parking_approach_seconds', 4.0)    # 偏左進入停車區的秒數
        self.declare_parameter('parking_detect_threshold', 0.40)   # 判斷有車的距離閾值 (m)
        self.declare_parameter('parking_turn_speed', 1.2)          # 停車轉彎速度
        self.declare_parameter('parking_turn_duration', 1.3)       # 停車轉 90° 秒數
        self.declare_parameter('parking_forward_speed', 0.08)      # 進入/倒車速度
        self.declare_parameter('parking_forward_duration', 2.0)    # 進入停車格秒數
        self.declare_parameter('parking_stop_duration', 1.0)       # 停止秒數
        self.declare_parameter('parking_reverse_duration', 2.0)    # 倒車秒數
        self.declare_parameter('parking_exit_seconds', 4.0)        # 出關卡偏左巡線秒數

        # 讀取參數
        self.max_vel = self.get_parameter('lane_follow_max_vel').value
        self.image_center_default = self.get_parameter('image_center').value
        self.image_center = self.image_center_default
        self.kp = self.get_parameter('kp_angular').value

        self.intersection_offset = self.get_parameter('intersection_offset').value
        self.intersection_drive_time = self.get_parameter(
            'intersection_drive_seconds').value
        self.intersection_return_time = self.get_parameter(
            'intersection_return_seconds').value

        self.obstacle_dist = self.get_parameter('obstacle_distance').value
        self.obs_turn_speed = self.get_parameter('obstacle_turn_speed').value
        self.obs_turn_dur = self.get_parameter('obstacle_turn_duration').value
        self.obs_fwd_speed = self.get_parameter('obstacle_forward_speed').value
        self.obs_fwd_dur = self.get_parameter('obstacle_forward_duration').value
        self.obs_fwd2_dur = self.get_parameter('obstacle_forward2_duration').value
        self.obs_count_max = self.get_parameter('obstacle_count_max').value

        self.parking_approach_time = self.get_parameter(
            'parking_approach_seconds').value
        self.parking_detect_thresh = self.get_parameter(
            'parking_detect_threshold').value
        self.parking_turn_speed = self.get_parameter('parking_turn_speed').value
        self.parking_turn_dur = self.get_parameter('parking_turn_duration').value
        self.parking_fwd_speed = self.get_parameter('parking_forward_speed').value
        self.parking_fwd_dur = self.get_parameter('parking_forward_duration').value
        self.parking_stop_dur = self.get_parameter('parking_stop_duration').value
        self.parking_reverse_dur = self.get_parameter(
            'parking_reverse_duration').value
        self.parking_exit_time = self.get_parameter('parking_exit_seconds').value

        # ---------- 狀態 ----------
        self.state = MissionState.TRAFFIC_LIGHT
        self.state_enter_time = self.get_clock().now()

        self.lane_center = self.image_center
        self.traffic_light = 0
        self.detected_sign = 0
        self.detected_parking = 0
        self.intersection_direction = None

        # 避障用
        self.scan_ranges = []
        self.obstacle_avoid_dir = 0
        self.obstacle_count = 0

        # 停車用
        self.parking_side = None     # 'left' 或 'right'

        # ---------- QoS ----------
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # ---------- 訂閱 ----------
        self.create_subscription(
            Float64, '/detect/lane', self.cb_lane, qos)
        self.create_subscription(
            UInt8, '/detect/traffic_light', self.cb_traffic_light, 10)
        self.create_subscription(
            UInt8, '/detect/traffic_sign', self.cb_sign, qos)
        self.create_subscription(
            UInt8, '/detect/parking_sign', self.cb_parking_sign, qos)
        self.create_subscription(
            LaserScan, '/scan', self.cb_scan, qos)

        # ---------- 發佈 ----------
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        self.state_pub = self.create_publisher(UInt8, '/mission/state', 1)

        # ---------- 主迴圈 20 Hz ----------
        self.create_timer(0.05, self.main_loop)

        self.get_logger().info('控制器啟動, 等待綠燈...')

    # ============================================================
    #                       Callbacks
    # ============================================================
    def cb_lane(self, msg: Float64):
        self.lane_center = msg.data

    def cb_traffic_light(self, msg: UInt8):
        self.traffic_light = msg.data

    def cb_sign(self, msg: UInt8):
        if msg.data:
            self.detected_sign = msg.data

    def cb_parking_sign(self, msg: UInt8):
        if msg.data:
            self.detected_parking = msg.data

    def cb_scan(self, msg: LaserScan):
        self.scan_ranges = list(msg.ranges)

    # ============================================================
    #                    主迴圈
    # ============================================================
    def main_loop(self):
        s = UInt8()
        s.data = int(self.state)
        self.state_pub.publish(s)

        if self.state == MissionState.IDLE:
            self.publish_stop()
        elif self.state == MissionState.TRAFFIC_LIGHT:
            self.do_traffic_light()
        elif self.state == MissionState.LANE_FOLLOW:
            self.do_lane_follow()
        elif self.state == MissionState.INTERSECTION_WAIT:
            self.do_intersection_wait()
        elif self.state == MissionState.INTERSECTION_DRIVE:
            self.do_intersection_drive()
        elif self.state == MissionState.INTERSECTION_RETURN:
            self.do_intersection_return()
        elif self.state == MissionState.OBSTACLE_TURN1:
            self.do_obstacle_turn1()
        elif self.state == MissionState.OBSTACLE_FORWARD:
            self.do_obstacle_forward()
        elif self.state == MissionState.OBSTACLE_TURN2:
            self.do_obstacle_turn2()
        elif self.state == MissionState.OBSTACLE_FORWARD2:
            self.do_obstacle_forward2()
        elif self.state == MissionState.OBSTACLE_TURN3:
            self.do_obstacle_turn3()
        elif self.state == MissionState.PARKING_APPROACH:
            self.do_parking_approach()
        elif self.state == MissionState.PARKING_DETECT:
            self.do_parking_detect()
        elif self.state == MissionState.PARKING_TURN_IN:
            self.do_parking_turn_in()
        elif self.state == MissionState.PARKING_FORWARD:
            self.do_parking_forward()
        elif self.state == MissionState.PARKING_STOP:
            self.do_parking_stop()
        elif self.state == MissionState.PARKING_REVERSE:
            self.do_parking_reverse()
        elif self.state == MissionState.PARKING_TURN_OUT:
            self.do_parking_turn_out()
        elif self.state == MissionState.PARKING_EXIT:
            self.do_parking_exit()
        elif self.state == MissionState.FINISHED:
            self.publish_stop()

    # ============================================================
    #               紅綠燈
    # ============================================================
    def do_traffic_light(self):
        if self.traffic_light == TRAFFIC_GREEN:
            self.get_logger().info('綠燈, 開始巡線!')
            self.detected_sign = 0
            self.detected_parking = 0
            self.transition(MissionState.LANE_FOLLOW)
        else:
            self.publish_stop()

    # ============================================================
    #               巡線 + 偵測多種標誌 + 偵測障礙物
    # ============================================================
    def do_lane_follow(self):
        # 確保 image_center 是正常值
        self.image_center = self.image_center_default

        # 防止剛進入就被 sign 亂認觸發
        if self.time_in_state() < MIN_LANE_FOLLOW_TIME:
            self.detected_sign = 0
            self.detected_parking = 0

        # 過了最低停留時間才開始檢查標誌
        if self.time_in_state() >= MIN_LANE_FOLLOW_TIME:
            # 1. 優先檢查停車標誌
            if self.detected_parking == SIGN_PARKING_DETECTED:
                self.get_logger().info('偵測到停車標誌, 進入停車關卡')
                self.detected_parking = 0
                # 偏左巡黃線進入停車區
                self.image_center = self.image_center_default + self.intersection_offset
                self.transition(MissionState.PARKING_APPROACH)
                return

            # 2. 檢查岔路標誌
            if self.detected_sign == SIGN_INTERSECTION:
                self.get_logger().info('偵測到岔路標誌')
                self.detected_sign = 0
                self.transition(MissionState.INTERSECTION_WAIT)
                return

        # 3. 檢查 LiDAR 障礙物
        if self.check_obstacle_ahead():
            self.start_obstacle_avoidance()
            return

        self.publish_lane_follow()

    # ============================================================
    #          路口
    # ============================================================
    def do_intersection_wait(self):
        if self.detected_sign == SIGN_LEFT:
            self.get_logger().info('左轉指示 → 偏移巡左邊黃線')
            self.intersection_direction = 'left'
            self.image_center = self.image_center_default + self.intersection_offset
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return
        if self.detected_sign == SIGN_RIGHT:
            self.get_logger().info('右轉指示 → 偏移巡右邊白線')
            self.intersection_direction = 'right'
            self.image_center = self.image_center_default - self.intersection_offset
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return
        self.publish_lane_follow()

    def do_intersection_drive(self):
        self.publish_lane_follow()
        if self.time_in_state() > self.intersection_drive_time:
            self.get_logger().info('偏移巡線完成, 恢復正常巡線')
            self.image_center = self.image_center_default
            self.transition(MissionState.INTERSECTION_RETURN)

    def do_intersection_return(self):
        self.publish_lane_follow()
        if self.time_in_state() > self.intersection_return_time:
            self.get_logger().info('恢復完成, 回到正常巡線')
            self.detected_sign = 0
            self.detected_parking = 0
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #          LiDAR 障礙物偵測
    # ============================================================
    def check_obstacle_ahead(self) -> bool:
        if not self.scan_ranges:
            return False

        n = len(self.scan_ranges)
        front_idx = n // 2
        spread = 30

        start = max(0, front_idx - spread)
        end = min(n, front_idx + spread)

        front_ranges = []
        for i in range(start, end):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                front_ranges.append(r)

        if not front_ranges:
            return False
        return min(front_ranges) < self.obstacle_dist

    def start_obstacle_avoidance(self):
        if not self.scan_ranges:
            return

        n = len(self.scan_ranges)
        front_idx = n // 2
        spread = 30

        left_ranges = []
        for i in range(front_idx, min(n, front_idx + spread)):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                left_ranges.append(r)

        right_ranges = []
        for i in range(max(0, front_idx - spread), front_idx):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                right_ranges.append(r)

        left_min = min(left_ranges) if left_ranges else 999.0
        right_min = min(right_ranges) if right_ranges else 999.0

        if left_min < right_min:
            self.obstacle_avoid_dir = -1
            dir_name = '右'
        else:
            self.obstacle_avoid_dir = 1
            dir_name = '左'

        self.obstacle_count += 1
        self.get_logger().info(
            f'障礙物! 從{dir_name}邊繞 (第 {self.obstacle_count} 個)')
        self.transition(MissionState.OBSTACLE_TURN1)

    # ============================================================
    #          避障動作序列
    # ============================================================
    def do_obstacle_turn1(self):
        self.publish_cmd(0.0, self.obstacle_avoid_dir * self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD)

    def do_obstacle_forward(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd_dur:
            self.transition(MissionState.OBSTACLE_TURN2)

    def do_obstacle_turn2(self):
        self.publish_cmd(0.0, -self.obstacle_avoid_dir * self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD2)

    def do_obstacle_forward2(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd2_dur:
            self.transition(MissionState.OBSTACLE_TURN3)

    def do_obstacle_turn3(self):
        self.publish_cmd(0.0, self.obstacle_avoid_dir * self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.get_logger().info(f'避障完成! (已繞 {self.obstacle_count})')
            self.detected_sign = 0
            self.detected_parking = 0
            self.image_center = self.image_center_default
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #          停車動作序列
    # ============================================================

    def do_parking_approach(self):
        """步驟 1: 偏左巡黃線進入停車區"""
        # image_center 已經在 do_lane_follow 偏移過了
        self.publish_lane_follow()
        if self.time_in_state() > self.parking_approach_time:
            self.get_logger().info('停車: 到達停車區, 判斷左右哪格空')
            self.image_center = self.image_center_default
            self.transition(MissionState.PARKING_DETECT)

    def do_parking_detect(self):
        """步驟 2: 用 LiDAR 判斷左右哪格空 (左有車→停右, 右有車→停左)"""
        self.publish_stop()

        # 只判斷一次, 避免重複切換
        if self.time_in_state() < 0.5:
            return   # 等 LiDAR 資料穩定

        if not self.scan_ranges:
            self.get_logger().warn('停車: 無 LiDAR 資料, 預設停右邊')
            self.parking_side = 'right'
            self.transition(MissionState.PARKING_TURN_IN)
            return

        n = len(self.scan_ranges)
        # 左側: +90° 附近 (index = 3n/4)
        left_idx = 3 * n // 4
        # 右側: -90° 附近 (index = n/4)
        right_idx = n // 4
        spread = 20   # ±10° 範圍

        left_ranges = []
        for i in range(max(0, left_idx - spread), min(n, left_idx + spread)):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                left_ranges.append(r)

        right_ranges = []
        for i in range(max(0, right_idx - spread), min(n, right_idx + spread)):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                right_ranges.append(r)

        left_min = min(left_ranges) if left_ranges else 999.0
        right_min = min(right_ranges) if right_ranges else 999.0

        self.get_logger().info(
            f'停車: 左側最近 {left_min:.2f}m, 右側最近 {right_min:.2f}m '
            f'(閾值 {self.parking_detect_thresh}m)')

        # 左側有車 → 停右邊; 右側有車 → 停左邊
        if left_min < self.parking_detect_thresh:
            self.parking_side = 'right'
            self.get_logger().info('停車: 左側有車, 停右邊')
        elif right_min < self.parking_detect_thresh:
            self.parking_side = 'left'
            self.get_logger().info('停車: 右側有車, 停左邊')
        else:
            # 都沒車, 預設停右邊
            self.parking_side = 'right'
            self.get_logger().info('停車: 兩邊都空, 預設停右邊')

        self.transition(MissionState.PARKING_TURN_IN)

    def do_parking_turn_in(self):
        """步驟 3: 原地轉 90° 朝向空格"""
        # 停左邊 → 左轉 (正 angular); 停右邊 → 右轉 (負 angular)
        direction = 1 if self.parking_side == 'left' else -1
        self.publish_cmd(0.0, direction * self.parking_turn_speed)

        if self.time_in_state() > self.parking_turn_dur:
            self.get_logger().info('停車: 轉向完成, 前進進停車格')
            self.transition(MissionState.PARKING_FORWARD)

    def do_parking_forward(self):
        """步驟 4: 前進進入停車格"""
        self.publish_cmd(self.parking_fwd_speed, 0.0)
        if self.time_in_state() > self.parking_fwd_dur:
            self.get_logger().info('停車: 停止 1 秒')
            self.transition(MissionState.PARKING_STOP)

    def do_parking_stop(self):
        """步驟 5: 停止 1 秒"""
        self.publish_stop()
        if self.time_in_state() > self.parking_stop_dur:
            self.get_logger().info('停車: 倒車退出')
            self.transition(MissionState.PARKING_REVERSE)

    def do_parking_reverse(self):
        """步驟 6: 倒車退出停車格"""
        self.publish_cmd(-self.parking_fwd_speed, 0.0)
        if self.time_in_state() > self.parking_reverse_dur:
            self.get_logger().info('停車: 轉回車道方向')
            self.transition(MissionState.PARKING_TURN_OUT)

    def do_parking_turn_out(self):
        """步驟 7: 原地轉 90° 回車道方向 (和 TURN_IN 反方向)"""
        # 和 TURN_IN 反向
        direction = -1 if self.parking_side == 'left' else 1
        self.publish_cmd(0.0, direction * self.parking_turn_speed)

        if self.time_in_state() > self.parking_turn_dur:
            self.get_logger().info('停車: 偏左巡黃線出關卡')
            # 偏左巡黃線出關卡
            self.image_center = self.image_center_default + self.intersection_offset
            self.transition(MissionState.PARKING_EXIT)

    def do_parking_exit(self):
        """步驟 8: 偏左巡黃線出關卡"""
        self.publish_lane_follow()
        if self.time_in_state() > self.parking_exit_time:
            self.get_logger().info('停車: 完成! 回到正常巡線')
            self.image_center = self.image_center_default
            self.detected_sign = 0
            self.detected_parking = 0
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #                  巡線: P 控制
    # ============================================================
    def publish_lane_follow(self):
        error = self.lane_center - self.image_center
        angular = -self.kp * error
        angular = max(min(angular, 2.0), -2.0)
        linear = self.max_vel * (1.0 - min(abs(angular) / 2.0, 0.7))
        self.publish_cmd(linear, angular)

    # ============================================================
    #                  Helper
    # ============================================================
    def transition(self, new_state: MissionState):
        if new_state != self.state:
            self.get_logger().info(
                f'State: {self.state.name} -> {new_state.name}')
            self.state = new_state
            self.state_enter_time = self.get_clock().now()

    def time_in_state(self) -> float:
        now = self.get_clock().now()
        return (now - self.state_enter_time).nanoseconds * 1e-9

    def publish_cmd(self, linear: float, angular: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def publish_stop(self):
        self.publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = MissionControllerLaneTraffic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
