#!/usr/bin/env python3
"""
mission_controller_lane_traffic.py
====================================
精簡版任務控制器 — 紅綠燈 + 巡線 + 路口主動轉彎

狀態機 (寫死的轉換邏輯):
  IDLE
    -> 啟動後立刻進 TRAFFIC_LIGHT
  TRAFFIC_LIGHT
    -> 偵測到綠燈才切換到 LANE_FOLLOW
  LANE_FOLLOW
    -> 只偵測岔路標誌 (SIGN_INTERSECTION=1), 其他標誌都忽略
    -> 看到才切換到 INTERSECTION_WAIT
  INTERSECTION_WAIT
    -> 繼續巡線, 同時只偵測左轉(2)或右轉(3)標誌
    -> 看到方向後主動轉彎, 切換到 INTERSECTION_DRIVE
  INTERSECTION_DRIVE
    -> 不再巡線, 主動發送轉彎命令一段時間
    -> 時間到後切換到 FINISHED
  FINISHED
    -> 停車

Topic 訂閱:
  /detect/lane          (Float64) — 車道中心 x 座標
  /detect/traffic_light (UInt8)   — 0=無, 1=紅, 2=黃, 3=綠
  /detect/traffic_sign  (UInt8)   — 0=無, 1=岔路, 2=左, 3=右

Topic 發佈:
  /cmd_vel       (TwistStamped) — 速度指令
  /mission/state (UInt8)        — 當前狀態 (debug)
"""

from enum import IntEnum

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import UInt8, Float64
from geometry_msgs.msg import TwistStamped


class MissionState(IntEnum):
    IDLE = 0
    TRAFFIC_LIGHT = 1
    LANE_FOLLOW = 2
    INTERSECTION_WAIT = 3     # 看到岔路標誌後, 繼續巡線等左右指示
    INTERSECTION_DRIVE = 4    # 鎖定方向後, 主動轉彎
    FINISHED = 5


# 紅綠燈數值
TRAFFIC_RED = 1
TRAFFIC_YELLOW = 2
TRAFFIC_GREEN = 3

# 標誌數值 (來自 detect_intersection_sign)
SIGN_INTERSECTION = 1
SIGN_LEFT = 2
SIGN_RIGHT = 3


class MissionControllerLaneTraffic(Node):

    def __init__(self):
        super().__init__('mission_controller_lane_traffic')

        # ---------- 參數 ----------
        self.declare_parameter('lane_follow_max_vel', 0.10)
        self.declare_parameter('image_center', 500.0)
        self.declare_parameter('kp_angular', 0.0020)
        # 轉彎參數
        self.declare_parameter('turn_linear_vel', 0.08)    # 轉彎時的前進速度
        self.declare_parameter('turn_angular_vel', 0.8)    # 轉彎時的旋轉速度 (rad/s)
        self.declare_parameter('turn_duration_seconds', 3.0)  # 轉彎維持多久

        self.max_vel = self.get_parameter('lane_follow_max_vel').value
        self.image_center = self.get_parameter('image_center').value
        self.kp = self.get_parameter('kp_angular').value
        self.turn_linear = self.get_parameter('turn_linear_vel').value
        self.turn_angular = self.get_parameter('turn_angular_vel').value
        self.turn_duration = self.get_parameter('turn_duration_seconds').value

        # ---------- 狀態 ----------
        self.state = MissionState.TRAFFIC_LIGHT
        self.state_enter_time = self.get_clock().now()

        self.lane_center = self.image_center
        self.traffic_light = 0
        self.detected_sign = 0
        self.intersection_direction = None   # 'left' or 'right'

        # ---------- QoS ----------
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # ---------- 訂閱 ----------
        self.create_subscription(
            Float64, '/detect/lane', self.cb_lane, qos)
        self.create_subscription(
            UInt8, '/detect/traffic_light', self.cb_traffic_light, qos)
        self.create_subscription(
            UInt8, '/detect/traffic_sign', self.cb_sign, qos)

        # ---------- 發佈 ----------
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        self.state_pub = self.create_publisher(UInt8, '/mission/state', 1)

        # ---------- 主迴圈 20 Hz ----------
        self.create_timer(0.05, self.main_loop)

        self.get_logger().info('Lane & Traffic Light 控制器啟動, 等待綠燈...')

    # ============================================================
    #                       Callbacks
    # ============================================================
    def cb_lane(self, msg: Float64):
        self.lane_center = msg.data

    def cb_traffic_light(self, msg: UInt8):
        self.traffic_light = msg.data

    def cb_sign(self, msg: UInt8):
        # 0 是 "沒偵測到", 不覆蓋舊值 (避免閃爍的 0 清掉剛認到的標誌)
        if msg.data:
            self.detected_sign = msg.data

    # ============================================================
    #                    主迴圈
    # ============================================================
    def main_loop(self):
        # 發佈當前狀態 (debug 用)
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
        elif self.state == MissionState.FINISHED:
            self.publish_stop()

    # ============================================================
    #               紅綠燈: 等綠燈才出發
    # ============================================================
    def do_traffic_light(self):
        if self.traffic_light == TRAFFIC_GREEN:
            self.get_logger().info('偵測到綠燈, 開始巡線!')
            self.detected_sign = 0   # 清掉, 避免誤觸發
            self.transition(MissionState.LANE_FOLLOW)
        else:
            self.publish_stop()

    # ============================================================
    #               巡線: 只偵測岔路標誌
    # ============================================================
    def do_lane_follow(self):
        # 只接受岔路標誌, 其他標誌(左右等)全部忽略
        if self.detected_sign == SIGN_INTERSECTION:
            self.get_logger().info('偵測到岔路標誌, 進入路口等待區')
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_WAIT)
            return

        self.publish_lane_follow()

    # ============================================================
    #          路口等待: 繼續巡線, 等左右指示
    # ============================================================
    def do_intersection_wait(self):
        # 只接受左轉或右轉, 其他標誌全部忽略
        if self.detected_sign == SIGN_LEFT:
            self.get_logger().info('偵測到左轉指示, 開始主動左轉')
            self.intersection_direction = 'left'
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return

        if self.detected_sign == SIGN_RIGHT:
            self.get_logger().info('偵測到右轉指示, 開始主動右轉')
            self.intersection_direction = 'right'
            self.detected_sign = 0
            self.transition(MissionState.INTERSECTION_DRIVE)
            return

        # 還沒看到左右指示時, 繼續巡線
        self.publish_lane_follow()

    # ============================================================
    #          路口執行: 主動轉彎一段時間
    # ============================================================
    def do_intersection_drive(self):
        # 不再靠車道偵測, 直接發轉彎命令
        if self.intersection_direction == 'left':
            # 左轉: angular 正值
            self.publish_cmd(self.turn_linear, self.turn_angular)
        else:
            # 右轉: angular 負值
            self.publish_cmd(self.turn_linear, -self.turn_angular)

        elapsed = self.time_in_state()
        if elapsed > self.turn_duration:
            self.get_logger().info(
                f'路口轉彎完成 ({self.intersection_direction}), 結束')
            self.transition(MissionState.FINISHED)

    # ============================================================
    #                  巡線輔助: P 控制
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
