#!/usr/bin/env python3
"""
mission_controller.py
================================
AutoRace 全能賽主控制器 (ROS 2 Jazzy)

設計理念:
  - 訂閱官方 detect 節點輸出的 topic (車道、紅綠燈、交通標誌、LiDAR)
  - 用一個 enum-based 狀態機決定當下該執行哪一關的子邏輯
  - 唯一輸出: /control/cmd_vel  (傳給 turtlebot3_bringup 驅動輪子)
  - 任何一關都不阻塞主迴圈, 全部以 timer callback (20 Hz) 推進

關卡順序 (對應採智 2026 全能賽規則):
  1 紅綠燈     -> 看到綠燈才出發
  2 左右轉     -> 依照舉牌指示左/右轉
  3 避障       -> 繞過固定障礙物
  4 停車       -> 進入空車格停 1 秒再出發
  5 停止柵欄   -> 柵欄放下時必須停在感測器#3 之前
  6 隧道       -> 黑暗環境,只能靠 LiDAR

每一關失敗的判定:
  - 紅綠燈非綠燈通過 -> 此關 0 分
  - 左右轉錯誤方向 -> 0 分
  - 停到有虛擬車的車格 -> 0 分
  - 柵欄放下時通過感測器#3 -> 0 分
  - 隧道超時未出 -> 0 分
"""

from enum import IntEnum

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import UInt8, Float64
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan


class MissionState(IntEnum):
    IDLE = 0
    TRAFFIC_LIGHT = 1     # 任務 1
    LANE_FOLLOW = 2       # 兩關之間預設行為
    INTERSECTION = 3      # 任務 2
    OBSTACLE = 4          # 任務 3
    PARKING = 5           # 任務 4
    LEVEL_CROSSING = 6    # 任務 5 (停止柵欄)
    TUNNEL = 7            # 任務 6
    FINISHED = 8


# 紅綠燈 detect 節點輸出的數值定義 (官方 turtlebot3_autorace_detect 約定)
TRAFFIC_RED = 1
TRAFFIC_YELLOW = 2
TRAFFIC_GREEN = 3

# 交通標誌 detect 節點輸出的數值定義
SIGN_INTERSECTION = 1
SIGN_LEFT = 2
SIGN_RIGHT = 3
SIGN_CONSTRUCTION = 4   # 避障
SIGN_PARKING = 5
SIGN_LEVEL_CROSSING = 6
SIGN_TUNNEL = 7


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        # ---------- 參數宣告 ----------
        self.declare_parameter('lane_follow_max_vel', 0.18)
        self.declare_parameter('obstacle_trigger_distance', 0.35)
        self.declare_parameter('tunnel_trigger_distance', 0.50)
        self.declare_parameter('parking_dwell_seconds', 1.5)
        self.declare_parameter('total_time_limit_seconds', 300)

        self.max_vel = self.get_parameter('lane_follow_max_vel').value
        self.obstacle_trigger_dist = self.get_parameter('obstacle_trigger_distance').value
        self.tunnel_trigger_dist = self.get_parameter('tunnel_trigger_distance').value
        self.parking_dwell = self.get_parameter('parking_dwell_seconds').value
        self.time_limit = self.get_parameter('total_time_limit_seconds').value

        # ---------- 狀態 ----------
        self.state = MissionState.IDLE
        self.start_time = None
        self.state_enter_time = self.get_clock().now()

        # 感測器最新資料
        self.lane_center = 500.0   # 預設置中 (image width / 2)
        self.traffic_light = 0
        self.detected_sign = 0
        self.scan_ranges = []

        # 各任務內部子狀態
        self.intersection_direction = None   # 'left' or 'right'
        self.parking_phase = 0               # 0=找車格, 1=進入, 2=停留, 3=退出
        self.parking_dwell_start = None
        self.parking_target_side = 'left'    # 初始化避免 AttributeError
        self.parking_phase1_start = None     # 記錄 phase 1 進入時間
        self.parking_phase3_start = None     # 記錄 phase 3 進入時間

        # ---------- QoS ----------
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        # ---------- 訂閱 ----------
        self.create_subscription(
            Float64, '/detect/lane', self.cb_lane, qos)
        self.create_subscription(
            UInt8, '/detect/traffic_light', self.cb_traffic_light, qos)
        # 路口/左轉/右轉標誌 (detect_intersection_sign 發佈 1/2/3)
        self.create_subscription(
            UInt8, '/detect/traffic_sign', self.cb_sign, qos)
        # 其餘標誌各自有獨立 topic (每個偵測節點固定發佈 1=偵測到)
        self.create_subscription(
            UInt8, '/detect/construction_sign', self.cb_construction_sign, qos)
        self.create_subscription(
            UInt8, '/detect/parking_sign', self.cb_parking_sign, qos)
        self.create_subscription(
            UInt8, '/detect/level_crossing_sign', self.cb_level_crossing_sign, qos)
        self.create_subscription(
            UInt8, '/detect/tunnel_sign', self.cb_tunnel_sign, qos)
        self.create_subscription(
            LaserScan, '/scan', self.cb_scan, qos)

        # ---------- 發佈 ----------
        self.cmd_pub = self.create_publisher(TwistStamped, '/control/cmd_vel', 1)
        self.state_pub = self.create_publisher(UInt8, '/mission/state', 1)

        # ---------- 主迴圈 20 Hz ----------
        self.create_timer(0.05, self.main_loop)

        self.get_logger().info('Mission controller 啟動完成, 等待綠燈開賽...')
        self.state = MissionState.TRAFFIC_LIGHT

    # ============================================================
    #                       Callbacks
    # ============================================================
    def cb_lane(self, msg: Float64):
        self.lane_center = msg.data

    def cb_traffic_light(self, msg: UInt8):
        self.traffic_light = msg.data

    def cb_sign(self, msg: UInt8):
        # 來自 detect_intersection_sign: 1=路口, 2=左, 3=右
        if msg.data:
            self.detected_sign = msg.data

    def cb_construction_sign(self, msg: UInt8):
        if msg.data:
            self.detected_sign = SIGN_CONSTRUCTION

    def cb_parking_sign(self, msg: UInt8):
        if msg.data:
            self.detected_sign = SIGN_PARKING

    def cb_level_crossing_sign(self, msg: UInt8):
        if msg.data:
            self.detected_sign = SIGN_LEVEL_CROSSING

    def cb_tunnel_sign(self, msg: UInt8):
        if msg.data:
            self.detected_sign = SIGN_TUNNEL

    def cb_scan(self, msg: LaserScan):
        self.scan_ranges = list(msg.ranges)

    # ============================================================
    #                    主迴圈 (狀態分派)
    # ============================================================
    def main_loop(self):
        # 計時 & 超時保護
        if self.start_time is None and self.state != MissionState.IDLE:
            self.start_time = self.get_clock().now()

        if self.start_time is not None:
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
            if elapsed > self.time_limit and self.state != MissionState.FINISHED:
                self.get_logger().warn(f'總時間 {elapsed:.1f}s 超過上限, 停車')
                self.publish_stop()
                self.state = MissionState.FINISHED
                return

        # 發佈當前狀態 (除錯用)
        s = UInt8()
        s.data = int(self.state)
        self.state_pub.publish(s)

        # 分派
        handler = {
            MissionState.IDLE:           self.do_idle,
            MissionState.TRAFFIC_LIGHT:  self.do_traffic_light,
            MissionState.LANE_FOLLOW:    self.do_lane_follow,
            MissionState.INTERSECTION:   self.do_intersection,
            MissionState.OBSTACLE:       self.do_obstacle,
            MissionState.PARKING:        self.do_parking,
            MissionState.LEVEL_CROSSING: self.do_level_crossing,
            MissionState.TUNNEL:         self.do_tunnel,
            MissionState.FINISHED:       self.do_finished,
        }[self.state]
        handler()

    # ============================================================
    #               State transition helper
    # ============================================================
    def transition(self, new_state: MissionState):
        if new_state != self.state:
            self.get_logger().info(
                f'State: {self.state.name} -> {new_state.name}')
            self.state = new_state
            self.state_enter_time = self.get_clock().now()

    def time_in_state(self) -> float:
        return (self.get_clock().now() - self.state_enter_time).nanoseconds / 1e9

    # ============================================================
    #                關卡 1: 紅綠燈
    # ============================================================
    def do_traffic_light(self):
        # 規則: 紅 -> 黃 -> 綠 循環,只有綠燈時才能通過開始線
        if self.traffic_light == TRAFFIC_GREEN:
            self.get_logger().info('偵測到綠燈, 出發!')
            self.transition(MissionState.LANE_FOLLOW)
        else:
            self.publish_stop()

    # ============================================================
    #             兩關之間的預設: 跟車道
    # ============================================================
    def do_lane_follow(self):
        self.publish_lane_follow()

        # 看到下一個任務的標誌就切換
        if self.detected_sign == SIGN_INTERSECTION:
            self.transition(MissionState.INTERSECTION)
        elif self.detected_sign == SIGN_CONSTRUCTION:
            self.transition(MissionState.OBSTACLE)
        elif self.detected_sign == SIGN_PARKING:
            self.transition(MissionState.PARKING)
        elif self.detected_sign == SIGN_LEVEL_CROSSING:
            self.transition(MissionState.LEVEL_CROSSING)
        elif self.detected_sign == SIGN_TUNNEL:
            self.transition(MissionState.TUNNEL)

    # ============================================================
    #               關卡 2: 左右轉
    # ============================================================
    def do_intersection(self):
        # 進入後先持續看標誌, 鎖定方向; 超過 3 秒仍未看到就預設左轉繼續
        if self.intersection_direction is None:
            if self.detected_sign == SIGN_LEFT:
                self.intersection_direction = 'left'
                self.get_logger().info('指示牌: 左轉')
            elif self.detected_sign == SIGN_RIGHT:
                self.intersection_direction = 'right'
                self.get_logger().info('指示牌: 右轉')
            elif self.time_in_state() > 3.0:
                self.intersection_direction = 'left'
                self.get_logger().warn('方向標誌逾時未偵測, 預設左轉')
            self.publish_lane_follow()
            return

        # 已決定方向, 繼續跟車道直到通過路口
        # (官方車道偵測本身就會跟著正確分支走,
        #  這邊只做記錄, 真正的轉向靠車道偵測)
        self.publish_lane_follow()

        if self.time_in_state() > 8.0:
            # 路口已過, 重置並回到 lane follow 等下一個標誌
            self.intersection_direction = None
            self.detected_sign = 0
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #               關卡 3: 避障
    # ============================================================
    def do_obstacle(self):
        # 用 LiDAR 偵測前方是否有障礙物, 反應式繞行
        if not self.scan_ranges:
            self.publish_lane_follow()
            return

        front = self.front_min_range()
        if front < self.obstacle_trigger_dist * 0.7:
            # 太近, 往左閃
            self.publish_cmd(0.05, 1.0)
        elif front < self.obstacle_trigger_dist:
            self.publish_cmd(0.10, 0.5)
        else:
            self.publish_lane_follow()

        if self.time_in_state() > 12.0:
            self.detected_sign = 0
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #               關卡 4: 停車
    # ============================================================
    def do_parking(self):
        # 簡化邏輯:
        #   phase 0: 持續往前 + 用 LiDAR 掃左右兩側哪一格是空的
        #   phase 1: 進入空格
        #   phase 2: 停 parking_dwell 秒
        #   phase 3: 倒退/開出, 回到 lane follow
        if self.parking_phase == 0:
            empty_side = self.find_empty_parking_side()
            if empty_side is not None:
                self.get_logger().info(f'空車格在 {empty_side}, 進入')
                self.parking_target_side = empty_side
                self.parking_phase = 1
                self.parking_phase1_start = self.get_clock().now()  # 記錄 phase 1 開始時間
            else:
                self.publish_lane_follow()

        elif self.parking_phase == 1:
            # 簡單地往該側轉一個固定角度然後直走
            angular = 1.0 if self.parking_target_side == 'left' else -1.0
            self.publish_cmd(0.08, angular)
            phase1_elapsed = (
                self.get_clock().now() - self.parking_phase1_start
            ).nanoseconds / 1e9
            if phase1_elapsed > 2.0:
                self.parking_phase = 2
                self.parking_dwell_start = self.get_clock().now()

        elif self.parking_phase == 2:
            self.publish_stop()
            dwell = (self.get_clock().now()
                     - self.parking_dwell_start).nanoseconds / 1e9
            if dwell >= self.parking_dwell:
                self.parking_phase = 3
                self.parking_phase3_start = self.get_clock().now()

        elif self.parking_phase == 3:
            # 開出車格 (與進入相反方向)
            angular = -1.0 if self.parking_target_side == 'left' else 1.0
            self.publish_cmd(0.08, angular)
            phase3_elapsed = (
                self.get_clock().now() - self.parking_phase3_start
            ).nanoseconds / 1e9
            if phase3_elapsed > 2.0:
                self.parking_phase = 0
                self.detected_sign = 0
                self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #               關卡 5: 停止柵欄
    # ============================================================
    def do_level_crossing(self):
        # 偵測前方是否有紅白柵欄 (用 LiDAR 看一個固定距離有沒有東西)
        # 若柵欄放下 -> 停車等待; 若放開 -> 繼續
        if not self.scan_ranges:
            self.publish_lane_follow()
            return

        front = self.front_min_range()
        if 0.10 < front < 0.45:
            # 柵欄擋路, 停下來等
            self.publish_stop()
        else:
            self.publish_lane_follow()

        if self.time_in_state() > 30.0:
            self.detected_sign = 0
            self.transition(MissionState.LANE_FOLLOW)

    # ============================================================
    #               關卡 6: 隧道
    # ============================================================
    def do_tunnel(self):
        # 隧道內全黑, 相機沒用. 這裡用最簡單的牆面跟隨:
        #   左右各取一段 LiDAR 平均, 維持等距
        if not self.scan_ranges:
            self.publish_stop()
            return

        left = self.side_avg_range(left=True)
        right = self.side_avg_range(left=False)
        front = self.front_min_range()

        if front < self.tunnel_trigger_dist * 0.4:
            # 前方撞牆, 強制右轉
            self.publish_cmd(0.0, -0.8)
            return

        # 偏離中央就修正
        error = left - right
        angular = max(min(error * 1.5, 1.0), -1.0)
        self.publish_cmd(0.10, angular)

        # 出隧道後 (前方突然開闊很久) 結束
        if front > self.tunnel_trigger_dist * 3.0 and self.time_in_state() > 5.0:
            self.transition(MissionState.FINISHED)

    # ============================================================
    #               關卡完成
    # ============================================================
    def do_finished(self):
        self.publish_stop()

    def do_idle(self):
        self.publish_stop()

    # ============================================================
    #                  低階輔助函式
    # ============================================================
    def publish_lane_follow(self):
        """
        簡單 P 控制器: 把車道中心拉到影像中央 (假設 image width = 1000)
        實際上 turtlebot3_autorace 的 control_lane 節點也可以替代,
        這邊自己寫是為了能在每個關卡無縫切換速度.
        """
        center = 500.0
        error = self.lane_center - center
        kp = 0.0025
        angular = -kp * error
        # 限制
        angular = max(min(angular, 2.0), -2.0)

        # 轉彎時降速
        linear = self.max_vel * (1.0 - min(abs(angular) / 2.0, 0.7))
        self.publish_cmd(linear, angular)

    def publish_cmd(self, linear: float, angular: float):
        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.cmd_pub.publish(twist)

    def publish_stop(self):
        self.publish_cmd(0.0, 0.0)

    # ---------- LiDAR helpers ----------
    def front_min_range(self) -> float:
        """前方 ±15 度範圍內最小距離"""
        if not self.scan_ranges:
            return float('inf')
        n = len(self.scan_ranges)
        # 假設 0 度 = 正前方
        deg = 15
        idx = int(n * deg / 360)
        front = self.scan_ranges[:idx] + self.scan_ranges[-idx:]
        front = [r for r in front if 0.05 < r < 10.0]
        return min(front) if front else float('inf')

    def side_avg_range(self, left: bool) -> float:
        if not self.scan_ranges:
            return float('inf')
        n = len(self.scan_ranges)
        # 左側 ~90 度, 右側 ~270 度
        center_idx = int(n * (90 if left else 270) / 360)
        half = int(n * 20 / 360)
        seg = self.scan_ranges[max(0, center_idx - half):center_idx + half]
        seg = [r for r in seg if 0.05 < r < 10.0]
        return sum(seg) / len(seg) if seg else float('inf')

    def find_empty_parking_side(self):
        """
        左右兩個車格用 LiDAR 看哪一邊比較空.
        較遠 (沒被擋) 的那一邊就是空車格.
        """
        if not self.scan_ranges:
            return None
        left = self.side_avg_range(left=True)
        right = self.side_avg_range(left=False)
        threshold = 0.40
        if left > threshold and right < threshold:
            return 'left'
        if right > threshold and left < threshold:
            return 'right'
        if left > threshold and right > threshold:
            # 兩邊都還沒到, 還沒到車格區
            return None
        return None


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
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
