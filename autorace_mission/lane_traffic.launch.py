#!/usr/bin/env python3
"""
lane_traffic.launch.py
========================
Launch — 巡線 + 紅綠燈 + 路口 + 避障 + 停車
"""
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

    # ---------- 3. 紅綠燈偵測 ----------
    detect_traffic_light = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_autorace_detect'),
                'launch',
                'detect_traffic_light.launch.py',
            ])
        ]),
        launch_arguments={
            'calibration_mode': calibration_mode,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---------- 4. 路口/左右轉標誌偵測 ----------
    detect_intersection_sign = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_autorace_detect'),
                'launch',
                'detect_sign.launch.py',
            ])
        ]),
        launch_arguments={
            'mission': 'intersection',
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---------- 5. 停車標誌偵測 ----------
    detect_parking_sign = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('turtlebot3_autorace_detect'),
                'launch',
                'detect_sign.launch.py',
            ])
        ]),
        launch_arguments={
            'mission': 'parking',
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---------- 6. 任務控制器 ----------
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
            'kp_angular': 0.0020,
            # === 路口偏移巡線 ===
            'intersection_offset': 150.0,
            'intersection_drive_seconds': 5.0,
            'intersection_return_seconds': 3.0,
            # === 避障 ===
            'obstacle_distance': 0.30,
            'obstacle_turn_speed': 1.5,
            'obstacle_turn_duration': 1.05,
            'obstacle_forward_speed': 0.10,
            'obstacle_forward_duration': 1.5,
            'obstacle_forward2_duration': 1.5,
            'obstacle_count_max': 3,
            # === 停車 ===
            'parking_approach_seconds': 4.0,        # 偏左進入停車區秒數
            'parking_detect_threshold': 0.40,       # 判斷有車的距離閾值 (m)
            'parking_turn_speed': 1.2,              # 停車轉彎速度
            'parking_turn_duration': 1.3,           # 停車轉 90° 秒數
            'parking_forward_speed': 0.08,          # 進入/倒車速度
            'parking_forward_duration': 2.0,        # 進入停車格秒數
            'parking_stop_duration': 1.0,           # 停止秒數
            'parking_reverse_duration': 2.0,        # 倒車秒數
            'parking_exit_seconds': 4.0,            # 出關卡偏左巡線秒數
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
        detect_traffic_light,
        detect_intersection_sign,
        detect_parking_sign,
        mission_controller,
    ])
