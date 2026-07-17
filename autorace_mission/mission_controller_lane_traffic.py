#!/usr/bin/env python3
"""
mission_controller_lane_traffic.py
====================================
任務控制器 — 六關全部

  第一關: 紅綠燈    → 等綠燈出發
  第二關: 路口      → 偏移巡線左轉/右轉
  第三關: 避障      → 偵測 construction 標誌後, 用 LiDAR 繞 3 個障礙物
  第四關: 停車      → 偵測 parking 標誌後:
                        1. 偏左巡黃線
                        2. 直到眼前看不到黃線, 再前進 1 秒
                        3. LiDAR 掃左右找空格
                        4. 進停車格 → 停 → 倒退出來
                        5. 出停車格後偏左巡黃線
                        6. 直到偵測到左轉標誌, 往左轉
                        7. 三秒後回到正常巡線
  第五關: 停止柵欄  → 偵測 stop 標誌後, 前進一小段停 3.5 秒
  第六關: 隧道      → (預留, 目前巡線通過)
"""

from enum import IntEnum
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import UInt8, Float64
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan, Image


class MissionState(IntEnum):
    IDLE = 0
    TRAFFIC_LIGHT = 1
    LANE_FOLLOW = 2
    INTERSECTION_WAIT = 3
    INTERSECTION_DRIVE = 4
    INTERSECTION_RETURN = 5

    OBSTACLE_LANE_FOLLOW = 9
    OBSTACLE_TURN_RIGHT_1 = 10
    OBSTACLE_FORWARD_1A = 11
    OBSTACLE_TURN_LEFT_1 = 12
    OBSTACLE_FORWARD_1B = 13
    OBSTACLE_TURN_LEFT_2 = 14
    OBSTACLE_FORWARD_2A = 15
    OBSTACLE_TURN_RIGHT_2 = 16
    OBSTACLE_FORWARD_2B = 17
    OBSTACLE_TURN_RIGHT_3 = 18
    OBSTACLE_FORWARD_3A = 19
    OBSTACLE_TURN_LEFT_3 = 20
    OBSTACLE_FORWARD_3B = 21

    # 停車狀態
    PARKING_APPROACH_YELLOW = 30      # 偏左巡黃線, 等黃線消失
    PARKING_FORWARD_AFTER_YELLOW = 31 # 黃線消失後再前進 1 秒
    PARKING_SCAN = 32                 # LiDAR 掃側邊找空格
    PARKING_ALIGN = 33                # 對齊
    PARKING_TURN_IN = 34              # 轉向空格
    PARKING_FORWARD = 35              # 進停車格
    PARKING_STOP = 36                 # 停車
    PARKING_REVERSE = 37              # 倒退
    PARKING_TURN_OUT = 38             # 轉回車道方向
    PARKING_EXIT_YELLOW = 39          # 偏左巡黃線等左轉標誌
    PARKING_EXIT_TURN_LEFT = 40       # 偵測到左轉, 偏左巡線 3 秒

    STOPBAR_APPROACH = 50
    STOPBAR_WAIT = 51

    FINISHED = 99


TRAFFIC_GREEN = 3
SIGN_INTERSECTION = 1
SIGN_LEFT = 2
SIGN_RIGHT = 3
SIGN_PARKING_DETECTED = 1
SIGN_CONSTRUCTION_DETECTED = 1
SIGN_STOP_DETECTED = 1


class MissionControllerLaneTraffic(Node):

    def __init__(self):
        super().__init__('mission_controller_lane_traffic')

        # ---------- 巡線參數 ----------
        self.declare_parameter('lane_follow_max_vel', 0.10)
        self.declare_parameter('image_center', 500.0)
        self.declare_parameter('kp_angular', 0.0030)

        # ---------- 路口參數 ----------
        self.declare_parameter('intersection_offset', 150.0)
        self.declare_parameter('intersection_drive_seconds', 5.0)
        self.declare_parameter('intersection_return_seconds', 3.0)

        # ---------- 避障參數 ----------
        self.declare_parameter('obstacle_distance', 0.45)
        self.declare_parameter('obstacle_turn_speed', 1.2)
        self.declare_parameter('obstacle_turn_duration', 1.25)
        self.declare_parameter('obstacle_forward_speed', 0.10)
        self.declare_parameter('obstacle_forward1_duration', 1.5)
        self.declare_parameter('obstacle_forward2_duration', 1.5)
        self.declare_parameter('obstacle_count_max', 3)

        # ---------- 停車參數 ----------
        self.declare_parameter('parking_yellow_lost_threshold', 5)        # 連續幾幀黃線消失才確定 (避免雜訊)
        self.declare_parameter('parking_forward_after_yellow_dur', 1.0)   # 黃線消失後前進秒數
        self.declare_parameter('parking_scan_threshold', 0.40)            # LiDAR 偵測車的距離 (m)
        self.declare_parameter('parking_scan_max_seconds', 8.0)           # 掃描最長時間, 避免無限等待
        self.declare_parameter('parking_align_duration', 1.0)             # 偵測到車後再對齊秒數
        self.declare_parameter('parking_turn_speed', 1.2)                 # 停車轉向速度
        self.declare_parameter('parking_turn_duration', 1.3)              # 轉 90° 秒數
        self.declare_parameter('parking_forward_speed', 0.08)             # 進入/倒退速度
        self.declare_parameter('parking_forward_duration', 1.5)           # 進停車格秒數
        self.declare_parameter('parking_stop_duration', 1.0)              # 停車秒數
        self.declare_parameter('parking_reverse_duration', 1.5)           # 倒退秒數
        self.declare_parameter('parking_exit_max_seconds', 10.0)          # 等左轉標誌最長時間
        self.declare_parameter('parking_exit_turn_seconds', 3.0)          # 左轉後偏左巡線秒數

        # ---------- 停止柵欄參數 ----------
        self.declare_parameter('stopbar_approach_duration', 1.0)
        self.declare_parameter('stopbar_wait_duration', 3.5)              # 改成 3.5 秒

        # 讀取參數
        self.max_vel = float(self.get_parameter('lane_follow_max_vel').value)
        self.image_center_default = float(self.get_parameter('image_center').value)
        self.image_center = self.image_center_default
        self.kp = float(self.get_parameter('kp_angular').value)

        self.intersection_offset = float(self.get_parameter('intersection_offset').value)
        self.intersection_drive_time = float(self.get_parameter('intersection_drive_seconds').value)
        self.intersection_return_time = float(self.get_parameter('intersection_return_seconds').value)

        self.obstacle_dist = float(self.get_parameter('obstacle_distance').value)
        self.obs_turn_speed = float(self.get_parameter('obstacle_turn_speed').value)
        self.obs_turn_dur = float(self.get_parameter('obstacle_turn_duration').value)
        self.obs_fwd_speed = float(self.get_parameter('obstacle_forward_speed').value)
        self.obs_fwd1_dur = float(self.get_parameter('obstacle_forward1_duration').value)
        self.obs_fwd2_dur = float(self.get_parameter('obstacle_forward2_duration').value)
        self.obs_count_max = int(self.get_parameter('obstacle_count_max').value)

        self.parking_yellow_lost_thresh = int(self.get_parameter('parking_yellow_lost_threshold').value)
        self.parking_fwd_after_yellow = float(self.get_parameter('parking_forward_after_yellow_dur').value)
        self.parking_scan_thresh = float(self.get_parameter('parking_scan_threshold').value)
        self.parking_scan_max = float(self.get_parameter('parking_scan_max_seconds').value)
        self.parking_align_dur = float(self.get_parameter('parking_align_duration').value)
        self.parking_turn_speed = float(self.get_parameter('parking_turn_speed').value)
        self.parking_turn_dur = float(self.get_parameter('parking_turn_duration').value)
        self.parking_fwd_speed = float(self.get_parameter('parking_forward_speed').value)
        self.parking_fwd_dur = float(self.get_parameter('parking_forward_duration').value)
        self.parking_stop_dur = float(self.get_parameter('parking_stop_duration').value)
        self.parking_reverse_dur = float(self.get_parameter('parking_reverse_duration').value)
        self.parking_exit_max = float(self.get_parameter('parking_exit_max_seconds').value)
        self.parking_exit_turn_dur = float(self.get_parameter('parking_exit_turn_seconds').value)

        self.stopbar_approach_dur = float(self.get_parameter('stopbar_approach_duration').value)
        self.stopbar_wait_dur = float(self.get_parameter('stopbar_wait_duration').value)

        # ---------- 狀態 ----------
        self.state = MissionState.TRAFFIC_LIGHT
        self.state_enter_time = self.get_clock().now()

        self.lane_center = self.image_center
        self.traffic_light = 0
        self.detected_sign = 0
        self.detected_parking = 0
        self.detected_construction = 0
        self.detected_stop = 0
        self.intersection_direction = None
        self.scan_ranges = []
        self.obstacle_count = 0
        self.parking_side = None

        # 黃線偵測 (用於停車第一階段)
        self.yellow_lane_visible = True
        self.yellow_lost_count = 0  # 連續幾幀沒看到黃線

        # ---------- QoS ----------
        # 影像/感測器類用 BEST_EFFORT (高頻率, 容許丟失)
        qos_sensor = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        # 控制訊號類用 RELIABLE (確保收到)
        qos_reliable = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)

        # ---------- 訂閱 ----------
        # 車道中心: detect_lane 發的, 用 BEST_EFFORT
        self.create_subscription(Float64, '/detect/lane', self.cb_lane, qos_sensor)
        # 標誌訊號: YOLO 發的, 用 RELIABLE (避免漏掉重要事件)
        self.create_subscription(UInt8, '/detect/traffic_light', self.cb_traffic_light, qos_reliable)
        self.create_subscription(UInt8, '/detect/traffic_sign', self.cb_sign, qos_reliable)
        self.create_subscription(UInt8, '/detect/parking_sign', self.cb_parking_sign, qos_reliable)
        self.create_subscription(UInt8, '/detect/construction_sign', self.cb_construction_sign, qos_reliable)
        self.create_subscription(UInt8, '/detect/stop_sign', self.cb_stop_sign, qos_reliable)
        # LiDAR: 用 BEST_EFFORT (預設)
        self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_sensor)
        # 黃線影像 (判斷有無黃線, 用於停車)
        self.create_subscription(Image, '/detect/image_yellow_lane_marker',
                                 self.cb_yellow_image, qos_sensor)

        # ---------- 發佈 ----------
        # 控制訊號用 RELIABLE
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', qos_reliable)
        self.state_pub = self.create_publisher(UInt8, '/mission/state', qos_reliable)

        self.create_timer(0.05, self.main_loop)
        self.get_logger().info('控制器啟動, 等待綠燈...')

    # ============================================================
    #                       Callbacks
    # ============================================================
    def cb_lane(self, msg: Float64):
        self.lane_center = msg.data

    def cb_traffic_light(self, msg: UInt8):
        # 只在 TRAFFIC_LIGHT 狀態時接收紅綠燈
        if self.state == MissionState.TRAFFIC_LIGHT:
            self.traffic_light = msg.data

    def cb_sign(self, msg: UInt8):
        """traffic_sign topic: T岔路(1) / Left(2) / Right(3)"""
        if not msg.data:
            return

        # LANE_FOLLOW: 只接受 T岔路
        if self.state == MissionState.LANE_FOLLOW:
            if msg.data == SIGN_INTERSECTION:
                self.detected_sign = msg.data
        # INTERSECTION_WAIT: 只接受 左/右
        elif self.state == MissionState.INTERSECTION_WAIT:
            if msg.data in (SIGN_LEFT, SIGN_RIGHT):
                self.detected_sign = msg.data
        # PARKING_EXIT_YELLOW: 只接受 左轉標誌
        elif self.state == MissionState.PARKING_EXIT_YELLOW:
            if msg.data == SIGN_LEFT:
                self.detected_sign = msg.data

    def cb_parking_sign(self, msg: UInt8):
        if msg.data and self.state == MissionState.LANE_FOLLOW:
            self.detected_parking = msg.data

    def cb_construction_sign(self, msg: UInt8):
        if msg.data and self.state == MissionState.LANE_FOLLOW:
            self.detected_construction = msg.data

    def cb_stop_sign(self, msg: UInt8):
        if msg.data and self.state == MissionState.LANE_FOLLOW:
            self.detected_stop = msg.data

    def cb_scan(self, msg: LaserScan):
        self.scan_ranges = list(msg.ranges)

    def cb_yellow_image(self, msg: Image):
        """
        檢查黃線影像中是否有像素.
        detect_lane 發出的 image_yellow_lane_marker 是黃線的二值化結果,
        如果幾乎沒有像素表示眼前看不到黃線了.
        """
        # 簡單統計: 計算 data 中非零 byte 的比例
        # 如果非零比例 < 1%, 視為沒有黃線
        if not msg.data:
            self.yellow_lane_visible = False
            return

        # 抽樣計算 (避免處理整張圖太慢)
        data = msg.data
        sample_step = max(1, len(data) // 1000)
        nonzero_count = 0
        sample_total = 0
        for i in range(0, len(data), sample_step):
            sample_total += 1
            if data[i] != 0:
                nonzero_count += 1

        ratio = nonzero_count / sample_total if sample_total > 0 else 0.0
        self.yellow_lane_visible = ratio > 0.01  # 1% 閾值

    # ============================================================
    #                    主迴圈
    # ============================================================
    def main_loop(self):
        s = UInt8()
        s.data = int(self.state)
        self.state_pub.publish(s)

        handler = {
            MissionState.IDLE: self.publish_stop,
            MissionState.TRAFFIC_LIGHT: self.do_traffic_light,
            MissionState.LANE_FOLLOW: self.do_lane_follow,
            MissionState.INTERSECTION_WAIT: self.do_intersection_wait,
            MissionState.INTERSECTION_DRIVE: self.do_intersection_drive,
            MissionState.INTERSECTION_RETURN: self.do_intersection_return,
            MissionState.OBSTACLE_LANE_FOLLOW: self.do_obstacle_lane_follow,
            MissionState.OBSTACLE_TURN_RIGHT_1: self.do_obstacle_turn_right_1,
            MissionState.OBSTACLE_FORWARD_1A: self.do_obstacle_forward_1a,
            MissionState.OBSTACLE_TURN_LEFT_1: self.do_obstacle_turn_left_1,
            MissionState.OBSTACLE_FORWARD_1B: self.do_obstacle_forward_1b,
            MissionState.OBSTACLE_TURN_LEFT_2: self.do_obstacle_turn_left_2,
            MissionState.OBSTACLE_FORWARD_2A: self.do_obstacle_forward_2a,
            MissionState.OBSTACLE_TURN_RIGHT_2: self.do_obstacle_turn_right_2,
            MissionState.OBSTACLE_FORWARD_2B: self.do_obstacle_forward_2b,
            MissionState.OBSTACLE_TURN_RIGHT_3: self.do_obstacle_turn_right_3,
            MissionState.OBSTACLE_FORWARD_3A: self.do_obstacle_forward_3a,
            MissionState.OBSTACLE_TURN_LEFT_3: self.do_obstacle_turn_left_3,
            MissionState.OBSTACLE_FORWARD_3B: self.do_obstacle_forward_3b,
            MissionState.PARKING_APPROACH_YELLOW: self.do_parking_approach_yellow,
            MissionState.PARKING_FORWARD_AFTER_YELLOW: self.do_parking_forward_after_yellow,
            MissionState.PARKING_SCAN: self.do_parking_scan,
            MissionState.PARKING_ALIGN: self.do_parking_align,
            MissionState.PARKING_TURN_IN: self.do_parking_turn_in,
            MissionState.PARKING_FORWARD: self.do_parking_forward,
            MissionState.PARKING_STOP: self.do_parking_stop,
            MissionState.PARKING_REVERSE: self.do_parking_reverse,
            MissionState.PARKING_TURN_OUT: self.do_parking_turn_out,
            MissionState.PARKING_EXIT_YELLOW: self.do_parking_exit_yellow,
            MissionState.PARKING_EXIT_TURN_LEFT: self.do_parking_exit_turn_left,
            MissionState.STOPBAR_APPROACH: self.do_stopbar_approach,
            MissionState.STOPBAR_WAIT: self.do_stopbar_wait,
            MissionState.FINISHED: self.publish_stop,
        }.get(self.state)

        if handler:
            handler()

    # ============================================================
    #               紅綠燈 (第一關)
    # ============================================================
    def do_traffic_light(self):
        if self.traffic_light == TRAFFIC_GREEN:
            self.get_logger().info('綠燈, 開始巡線!')
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)
        else:
            self.publish_stop()

    # ============================================================
    #               巡線
    # ============================================================
    def do_lane_follow(self):
        self.image_center = self.image_center_default

        # 1. T岔路標誌 (第二關)
        if self.detected_sign == SIGN_INTERSECTION:
            self.get_logger().info('偵測到 T岔路標誌, 進入路口等待狀態')
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_WAIT)
            return

        # 2. 施工標誌 (第三關)
        if self.detected_construction == SIGN_CONSTRUCTION_DETECTED:
            self.get_logger().info('偵測到施工標誌, 進入避障模式')
            self.detected_construction = 0
            self.transition(MissionState.OBSTACLE_LANE_FOLLOW)
            return

        # 3. 停車標誌 (第四關) → 改用新的偏左巡黃線邏輯
        if self.detected_parking == SIGN_PARKING_DETECTED:
            self.get_logger().info('偵測到停車標誌, 開始偏左巡黃線')
            self.detected_parking = 0
            # 偏左巡黃線: image_center 往右偏, 讓車靠左
            self.image_center = self.image_center_default + self.intersection_offset
            self.yellow_lost_count = 0
            self.transition(MissionState.PARKING_APPROACH_YELLOW)
            return

        # 4. 停止標誌 (第五關)
        if self.detected_stop == SIGN_STOP_DETECTED:
            self.get_logger().info('偵測到停止標誌, 前進一小段後停車')
            self.detected_stop = 0
            self.transition(MissionState.STOPBAR_APPROACH)
            return

        self.publish_lane_follow()

    # ============================================================
    #          路口 (第二關)
    # ============================================================
    def do_intersection_wait(self):
        if self.detected_sign == SIGN_LEFT:
            self.get_logger().info('偵測到左轉標誌, 開始偏左巡黃線')
            self.intersection_direction = 'left'
            self.image_center = self.image_center_default + self.intersection_offset
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return
        if self.detected_sign == SIGN_RIGHT:
            self.get_logger().info('偵測到右轉標誌, 開始偏右巡白線')
            self.intersection_direction = 'right'
            self.image_center = self.image_center_default - self.intersection_offset
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return
        self.publish_lane_follow()

    def do_intersection_drive(self):
        self.publish_lane_follow()
        if self.time_in_state() > self.intersection_drive_time:
            self.get_logger().info('路口偏移巡線結束, 恢復正常')
            self.image_center = self.image_center_default
            self.transition(MissionState.INTERSECTION_RETURN)

    def do_intersection_return(self):
        self.publish_lane_follow()
        if self.time_in_state() > self.intersection_return_time:
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #          避障 (第三關)
    # ============================================================
    def do_obstacle_lane_follow(self):
        if self.check_obstacle_ahead():
            self.obstacle_count += 1
            if self.obstacle_count == 1:
                self.get_logger().info('避障 1/3: 右→1.5s→左→1.5s')
                self.transition(MissionState.OBSTACLE_TURN_RIGHT_1)
            elif self.obstacle_count == 2:
                self.get_logger().info('避障 2/3: 左→3s→右→1.5s')
                self.transition(MissionState.OBSTACLE_TURN_LEFT_2)
            elif self.obstacle_count == 3:
                self.get_logger().info('避障 3/3: 右→3s→左→1.5s')
                self.transition(MissionState.OBSTACLE_TURN_RIGHT_3)
            return
        self.publish_lane_follow()

    # ========== 避障 1: 右 → 1.5s → 左 → 1.5s ==========
    def do_obstacle_turn_right_1(self):
        self.publish_cmd(0.0, -self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_1A)

    def do_obstacle_forward_1a(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd1_dur:
            self.transition(MissionState.OBSTACLE_TURN_LEFT_1)

    def do_obstacle_turn_left_1(self):
        self.publish_cmd(0.0, self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_1B)

    def do_obstacle_forward_1b(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd2_dur:
            self.get_logger().info('✅ 避障 1 完成!')
            self.transition(MissionState.OBSTACLE_LANE_FOLLOW)

    # ========== 避障 2: 左 → 3s → 右 → 1.5s ==========
    def do_obstacle_turn_left_2(self):
        self.publish_cmd(0.0, self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_2A)

    def do_obstacle_forward_2a(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > 3.0:
            self.transition(MissionState.OBSTACLE_TURN_RIGHT_2)

    def do_obstacle_turn_right_2(self):
        self.publish_cmd(0.0, -self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_2B)

    def do_obstacle_forward_2b(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd2_dur:
            self.get_logger().info('✅ 避障 2 完成!')
            self.transition(MissionState.OBSTACLE_LANE_FOLLOW)

    # ========== 避障 3: 右 → 3s → 左 → 1.5s ==========
    def do_obstacle_turn_right_3(self):
        self.publish_cmd(0.0, -self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_3A)

    def do_obstacle_forward_3a(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > 3.0:
            self.transition(MissionState.OBSTACLE_TURN_LEFT_3)

    def do_obstacle_turn_left_3(self):
        self.publish_cmd(0.0, self.obs_turn_speed)
        if self.time_in_state() > self.obs_turn_dur:
            self.transition(MissionState.OBSTACLE_FORWARD_3B)

    def do_obstacle_forward_3b(self):
        self.publish_cmd(self.obs_fwd_speed, 0.0)
        if self.time_in_state() > self.obs_fwd2_dur:
            self.get_logger().info('✅ 避障 3 完成! 回到正常巡線')
            self.obstacle_count = 0
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #          停車 (第四關) — 新邏輯
    # ============================================================
    def do_parking_approach_yellow(self):
        """偏左巡黃線, 直到眼前看不到黃線"""
        self.publish_lane_follow()

        # 連續多幀沒看到黃線才確定 (避免雜訊閃爍)
        if not self.yellow_lane_visible:
            self.yellow_lost_count += 1
        else:
            self.yellow_lost_count = 0

        if self.yellow_lost_count >= self.parking_yellow_lost_thresh:
            self.get_logger().info('停車: 黃線消失, 再前進 1 秒')
            self.transition(MissionState.PARKING_FORWARD_AFTER_YELLOW)

    def do_parking_forward_after_yellow(self):
        """黃線消失後再直走 1 秒, 進入停車區域"""
        # 直走, 不轉
        self.publish_cmd(self.max_vel, 0.0)
        if self.time_in_state() > self.parking_fwd_after_yellow:
            self.get_logger().info('停車: 開始 LiDAR 掃描側邊')
            self.transition(MissionState.PARKING_SCAN)

    def do_parking_scan(self):
        """LiDAR 掃左右兩側找空位"""
        # 慢速直走, 邊走邊掃
        self.publish_cmd(self.parking_fwd_speed, 0.0)

        if not self.scan_ranges:
            return

        n = len(self.scan_ranges)
        # TurtleBot3 RPLIDAR (逆時針, 0度=正後方):
        #   ranges[n/4]   = 正左方
        #   ranges[3n/4]  = 正右方
        left_idx = n // 4
        right_idx = 3 * n // 4
        spread = 20

        left_min = self.get_min_in_range(left_idx, spread)
        right_min = self.get_min_in_range(right_idx, spread)

        # 每秒印一次 log
        if int(self.time_in_state() * 2) % 2 == 0:
            self.get_logger().info(
                f'停車掃描: 左={left_min:.2f}m, 右={right_min:.2f}m '
                f'(閾值={self.parking_scan_thresh:.2f}m)')

        if left_min < self.parking_scan_thresh or right_min < self.parking_scan_thresh:
            if left_min < right_min:
                self.parking_side = 'right'  # 左邊有車, 停右邊
                self.get_logger().info(
                    f'停車: 左側有車 ({left_min:.2f}m), 停右邊 → 右轉')
            else:
                self.parking_side = 'left'   # 右邊有車, 停左邊
                self.get_logger().info(
                    f'停車: 右側有車 ({right_min:.2f}m), 停左邊 → 左轉')
            self.transition(MissionState.PARKING_ALIGN)
            return

        # 超時保護
        if self.time_in_state() > self.parking_scan_max:
            self.get_logger().warn('停車: 掃描超時, 預設停右邊')
            self.parking_side = 'right'
            self.transition(MissionState.PARKING_ALIGN)

    def do_parking_align(self):
        """偵測到車後再前進對齊"""
        self.publish_cmd(self.parking_fwd_speed, 0.0)
        if self.time_in_state() > self.parking_align_dur:
            self.get_logger().info('停車: 對齊完成, 轉向空格')
            self.transition(MissionState.PARKING_TURN_IN)

    def do_parking_turn_in(self):
        """轉向空格 (停左邊就左轉, 停右邊就右轉)"""
        direction = 1 if self.parking_side == 'left' else -1
        self.publish_cmd(0.0, direction * self.parking_turn_speed)
        if self.time_in_state() > self.parking_turn_dur:
            self.get_logger().info('停車: 前進進停車格')
            self.transition(MissionState.PARKING_FORWARD)

    def do_parking_forward(self):
        """直走進停車格"""
        self.publish_cmd(self.parking_fwd_speed, 0.0)
        if self.time_in_state() > self.parking_fwd_dur:
            self.get_logger().info('停車: 完全停車')
            self.transition(MissionState.PARKING_STOP)

    def do_parking_stop(self):
        """停車 1 秒"""
        self.publish_stop()
        if self.time_in_state() > self.parking_stop_dur:
            self.get_logger().info('停車: 倒退')
            self.transition(MissionState.PARKING_REVERSE)

    def do_parking_reverse(self):
        """倒退出停車格"""
        self.publish_cmd(-self.parking_fwd_speed, 0.0)
        if self.time_in_state() > self.parking_reverse_dur:
            self.get_logger().info('停車: 轉回車道方向')
            self.transition(MissionState.PARKING_TURN_OUT)

    def do_parking_turn_out(self):
        """轉回車道方向 (和 TURN_IN 相反方向)"""
        direction = -1 if self.parking_side == 'left' else 1
        self.publish_cmd(0.0, direction * self.parking_turn_speed)
        if self.time_in_state() > self.parking_turn_dur:
            self.get_logger().info('停車: 偏左巡黃線, 等左轉標誌')
            # 偏左巡黃線
            self.image_center = self.image_center_default + self.intersection_offset
            self.transition(MissionState.PARKING_EXIT_YELLOW)

    def do_parking_exit_yellow(self):
        """出停車格後偏左巡黃線, 等待左轉標誌"""
        self.publish_lane_follow()

        # 偵測到左轉標誌
        if self.detected_sign == SIGN_LEFT:
            self.get_logger().info('偵測到左轉標誌, 偏左巡線 3 秒')
            self.detected_sign = 0
            # 維持偏左巡線
            self.image_center = self.image_center_default + self.intersection_offset
            self.transition(MissionState.PARKING_EXIT_TURN_LEFT)
            return

        # 超時保護: 太久沒看到左轉標誌就直接走
        if self.time_in_state() > self.parking_exit_max:
            self.get_logger().warn('停車: 等待左轉標誌超時, 直接回到正常巡線')
            self.image_center = self.image_center_default
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)

    def do_parking_exit_turn_left(self):
        """偵測到左轉後, 偏左巡線 3 秒"""
        self.publish_lane_follow()
        if self.time_in_state() > self.parking_exit_turn_dur:
            self.get_logger().info('✅ 停車關完成! 回到正常巡線')
            self.image_center = self.image_center_default
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #          停止柵欄 (第五關)
    # ============================================================
    def do_stopbar_approach(self):
        """偵測到 stop 標誌後, 繼續巡線前進一小段"""
        self.publish_lane_follow()
        if self.time_in_state() > self.stopbar_approach_dur:
            self.get_logger().info(f'停止柵欄: 停車等待 {self.stopbar_wait_dur} 秒')
            self.transition(MissionState.STOPBAR_WAIT)

    def do_stopbar_wait(self):
        """完全停車等待柵欄抬起"""
        self.publish_stop()
        if self.time_in_state() > self.stopbar_wait_dur:
            self.get_logger().info('停止柵欄: 等待完成, 繼續巡線')
            self.clear_all_signs()
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #                  LiDAR 工具
    # ============================================================
    def get_min_in_range(self, center_idx: int, spread: int) -> float:
        """在 LiDAR 索引範圍內取最小距離"""
        if not self.scan_ranges:
            return 999.0
        n = len(self.scan_ranges)
        start = max(0, center_idx - spread)
        end = min(n, center_idx + spread)
        valid = []
        for i in range(start, end):
            r = self.scan_ranges[i]
            if not math.isinf(r) and not math.isnan(r) and r > 0.01:
                valid.append(r)
        return min(valid) if valid else 999.0

    def check_obstacle_ahead(self) -> bool:
        if not self.scan_ranges:
            return False
        n = len(self.scan_ranges)
        front_idx = n // 2
        return self.get_min_in_range(front_idx, 30) < self.obstacle_dist

    # ============================================================
    #                  巡線 P 控制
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
    def clear_all_signs(self):
        self.detected_sign = 0
        self.detected_parking = 0
        self.detected_construction = 0
        self.detected_stop = 0

    def transition(self, new_state: MissionState):
        if new_state != self.state:
            self.get_logger().info(f'State: {self.state.name} -> {new_state.name}')
            self.state = new_state
            self.state_enter_time = self.get_clock().now()

    def time_in_state(self) -> float:
        return (self.get_clock().now() - self.state_enter_time).nanoseconds * 1e-9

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
        try:
            node.publish_stop()
        except Exception:
            pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
