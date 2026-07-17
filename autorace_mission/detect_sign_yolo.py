#!/usr/bin/env python3
"""
detect_sign_yolo.py
=====================
用 YOLOv8 偵測所有交通標誌，取代原本的 SIFT detect_sign 節點。

YOLO 類別對應:
  0: Barrier     → /detect/construction_sign (1)
  1: Green Light → /detect/traffic_light (3)
  2: Left        → /detect/traffic_sign (2)
  3: No Entry    → (不使用)
  4: Parking     → /detect/parking_sign (1)
  5: Red Light   → /detect/traffic_light (1)
  6: Right       → /detect/traffic_sign (3)
  7: Stop        → /detect/stop_sign (1)
  8: T           → /detect/traffic_sign (1) — 岔路
  9: Tunnel      → /detect/tunnel_sign (1)

發佈的 topic (和原本 SIFT 版本完全相容):
  /detect/traffic_light   UInt8  0=無, 1=紅燈, 3=綠燈
  /detect/traffic_sign    UInt8  0=無, 1=岔路(T), 2=左轉, 3=右轉
  /detect/construction_sign UInt8  0=無, 1=偵測到
  /detect/parking_sign    UInt8  0=無, 1=偵測到
  /detect/stop_sign       UInt8  0=無, 1=偵測到
  /detect/tunnel_sign     UInt8  0=無, 1=偵測到

需要:
  pip install ultralytics --break-system-packages
"""

import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import UInt8
from sensor_msgs.msg import Image

import cv2
import numpy as np
from cv_bridge import CvBridge

from ultralytics import YOLO


class DetectSignYolo(Node):

    def __init__(self):
        super().__init__('detect_sign_yolo')

        # ---------- 參數 ----------
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.60)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('input_size', 640)

        model_path = self.get_parameter('model_path').value
        self.conf_thresh = self.get_parameter('confidence_threshold').value
        image_topic = self.get_parameter('image_topic').value
        self.input_size = self.get_parameter('input_size').value

        # ---------- 載入 YOLO 模型 ----------
        if not model_path or not os.path.exists(model_path):
            self.get_logger().error(f'模型檔案不存在: {model_path}')
            self.get_logger().error('請設定 model_path 參數')
            raise FileNotFoundError(f'YOLO model not found: {model_path}')

        self.get_logger().info(f'載入 YOLO 模型: {model_path}')
        self.model = YOLO(model_path)
        self.get_logger().info(f'模型類別: {self.model.names}')
        self.get_logger().info(f'信心閾值: {self.conf_thresh}')

        self.bridge = CvBridge()

        # ---------- QoS ----------
        cam_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        pub_qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)

        # ---------- 訂閱相機影像 ----------
        self.create_subscription(
            Image, image_topic, self.cb_image, cam_qos)

        # ---------- 發佈 topic ----------
        self.pub_traffic_light = self.create_publisher(
            UInt8, '/detect/traffic_light', pub_qos)
        self.pub_traffic_sign = self.create_publisher(
            UInt8, '/detect/traffic_sign', pub_qos)
        self.pub_construction = self.create_publisher(
            UInt8, '/detect/construction_sign', pub_qos)
        self.pub_parking = self.create_publisher(
            UInt8, '/detect/parking_sign', pub_qos)
        self.pub_stop = self.create_publisher(
            UInt8, '/detect/stop_sign', pub_qos)
        self.pub_tunnel = self.create_publisher(
            UInt8, '/detect/tunnel_sign', pub_qos)

        self.get_logger().info(
            f'YOLO 偵測節點啟動, 訂閱 {image_topic}')

    def cb_image(self, msg: Image):
        """收到影像, 用 YOLO 推論"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'影像轉換失敗: {e}')
            return

        # YOLO 推論
        results = self.model.predict(
            cv_image,
            imgsz=self.input_size,
            conf=self.conf_thresh,
            verbose=False,
        )

        # 初始化偵測結果
        traffic_light_val = 0   # 0=無, 1=紅燈, 3=綠燈
        traffic_sign_val = 0    # 0=無, 1=岔路(T), 2=左, 3=右
        construction_val = 0    # 0=無, 1=偵測到
        parking_val = 0         # 0=無, 1=偵測到
        stop_val = 0            # 0=無, 1=偵測到
        tunnel_val = 0          # 0=無, 1=偵測到

        # 解析結果 — 取信心度最高的
        if len(results) > 0 and results[0].boxes is not None:
            boxes = results[0].boxes

            for i in range(len(boxes)):
                cls_id = int(boxes.cls[i].item())
                conf = float(boxes.conf[i].item())
                cls_name = self.model.names[cls_id]

                if cls_id == 0:     # Barrier → 施工標誌
                    construction_val = 1
                elif cls_id == 1:   # Green Light
                    traffic_light_val = 3
                elif cls_id == 2:   # Left
                    traffic_sign_val = 2
                elif cls_id == 3:   # No Entry (暫不使用)
                    pass
                elif cls_id == 4:   # Parking
                    parking_val = 1
                elif cls_id == 5:   # Red Light
                    if traffic_light_val != 3:  # 綠燈優先
                        traffic_light_val = 1
                elif cls_id == 6:   # Right
                    traffic_sign_val = 3
                elif cls_id == 7:   # Stop
                    stop_val = 1
                elif cls_id == 8:   # T (岔路)
                    traffic_sign_val = 1
                elif cls_id == 9:   # Tunnel
                    tunnel_val = 1

                self.get_logger().info(
                    f'偵測到: {cls_name} (conf={conf:.2f})')

        # 發佈結果
        msg_tl = UInt8()
        msg_tl.data = traffic_light_val
        self.pub_traffic_light.publish(msg_tl)

        msg_ts = UInt8()
        msg_ts.data = traffic_sign_val
        self.pub_traffic_sign.publish(msg_ts)

        msg_con = UInt8()
        msg_con.data = construction_val
        self.pub_construction.publish(msg_con)

        msg_park = UInt8()
        msg_park.data = parking_val
        self.pub_parking.publish(msg_park)

        msg_stop = UInt8()
        msg_stop.data = stop_val
        self.pub_stop.publish(msg_stop)

        msg_tun = UInt8()
        msg_tun.data = tunnel_val
        self.pub_tunnel.publish(msg_tun)


def main(args=None):
    rclpy.init(args=args)
    node = DetectSignYolo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
