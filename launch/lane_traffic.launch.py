#!/usr/bin/env python3
"""
lane_traffic.launch.py
========================
Launch — YOLO 統一偵測所有標誌和紅綠燈

節點:
  1. image_processing  (影像投影 / 補償)
  2. detect_lane       (車道偵測)
  3. detect_sign_yolo  (YOLO 偵測紅綠燈 + 所有標誌)
  4. mission_controller (任務控制器)

⚠️ 重要:
  - 所有時間/距離參數必須帶小數點 (例: 3.0 不是 3)
  - 整數參數不要加 .0 (例: obstacle_count_max=3, parking_yellow_lost_threshold=5)
  - YOLO 和 controller 的 QoS 都用 RELIABLE 確保訊號傳遞
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    calibration_mode = LaunchConfiguration('calibration_mode')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_calibration = DeclareLaunchArgument(
        'calibration_mode', default_value='False')
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='False')

    # ---------- 1. 影像補償 + 投影 ----------
    image_processing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_autorace_camera'),
                'launch',
                'extrinsic_camera_calibration.launch.py',
            ])
        ]),
        launch_arguments={
            'calibration_mode': calibration_mode,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---------- 2. 車道偵測 ----------
    detect_lane = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_autorace_detect'),
                'launch',
                'detect_lane.launch.py',
            ])
        ]),
        launch_arguments={
            'calibration_mode': calibration_mode,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---------- 3. YOLO 標誌偵測 (含紅綠燈) ----------
    model_path = os.path.expanduser(
        '~/turtlebot3_ws/src/autorace_mission/models/best.pt')

    detect_sign_yolo = Node(
        package='autorace_mission',
        executable='detect_sign_yolo',
        name='detect_sign_yolo',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'model_path': model_path,
            'confidence_threshold': 0.60,
            'image_topic': '/camera/image_raw',
            'input_size': 640,
        }],
    )

    # ---------- 4. 任務控制器 ----------
    mission_controller = Node(
        package='autorace_mission',
        executable='mission_controller_lane_traffic',
        name='mission_controller_lane_traffic',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,

            # === 巡線 ===
            'lane_follow_max_vel': 0.10,
            'image_center': 500.0,
            'kp_angular': 0.0030,

            # === 路口 (第二關) ===
            'intersection_offset': 150.0,
            'intersection_drive_seconds': 5.0,
            'intersection_return_seconds': 3.0,

            # === 避障 (第三關) ===
            'obstacle_distance': 0.30,
            'obstacle_turn_speed': 1.5,
            'obstacle_turn_duration': 1.05,
            'obstacle_forward_speed': 0.10,
            'obstacle_forward1_duration': 1.5,
            'obstacle_forward2_duration': 1.5,
            'obstacle_count_max': 3,                    # 整數

            # === 停車 (第四關) ===
            'parking_yellow_lost_threshold': 5,         # 整數: 連續幾幀沒黃線
            'parking_forward_after_yellow_dur': 1.0,    # 黃線消失後直走秒數
            'parking_scan_threshold': 0.40,             # LiDAR 偵測車的距離 (m)
            'parking_scan_max_seconds': 8.0,            # 掃描超時保護
            'parking_align_duration': 1.0,              # 偵測到車後再對齊
            'parking_turn_speed': 1.2,
            'parking_turn_duration': 1.3,               # 90° 轉向
            'parking_forward_speed': 0.08,
            'parking_forward_duration': 1.5,
            'parking_stop_duration': 1.0,
            'parking_reverse_duration': 1.5,
            'parking_exit_max_seconds': 10.0,           # 等左轉標誌超時保護
            'parking_exit_turn_seconds': 3.0,           # 偵測到左轉後巡線秒數

            # === 停止柵欄 (第五關) ===
            'stopbar_approach_duration': 1.0,
            'stopbar_wait_duration': 3.5,               # 改成 3.5 秒
        }],
        remappings=[
            ('/control/cmd_vel', '/cmd_vel'),
        ],
    )

    return LaunchDescription([
        declare_calibration,
        declare_sim_time,
        image_processing,
        detect_lane,
        detect_sign_yolo,
        mission_controller,
    ])
