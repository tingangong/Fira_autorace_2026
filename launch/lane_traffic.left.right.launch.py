#!/usr/bin/env python3
"""
lane_traffic.launch.py
========================
精簡版 Launch — 只跑巡線 + 紅綠燈 + 路口轉彎
啟動節點:
  1. image_compensation  — 亮度/對比補償
  2. image_projection    — 影像校正 (外參, 鳥瞰圖)
  3. detect_lane         — 車道偵測 -> /detect/lane
  4. detect_traffic_light— 紅綠燈偵測 -> /detect/traffic_light
  5. detect_intersection_sign — 路口標誌偵測 -> /detect/traffic_sign
  6. mission_controller_lane_traffic — 狀態機 (紅綠燈 + 巡線 + 路口轉彎)
前置條件 (另開 terminal):
  ros2 launch turtlebot3_bringup robot.launch.py
  ros2 launch turtlebot3_autorace_camera camera.launch.py
使用方式:
  ros2 launch autorace_mission lane_traffic.launch.py
  ros2 launch autorace_mission lane_traffic.launch.py calibration_mode:=True  # 校準模式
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
        'calibration_mode',
        default_value='False',
        description='True 開校準視窗, False 直接用存好的參數跑',
    )
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Gazebo 模擬時設 True',
    )
    # ---------- 1. 影像補償 + 投影 (鳥瞰圖) ----------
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
    # ---------- 5. 精簡任務控制器 ----------
    mission_controller = Node(
        package='autorace_mission',
        executable='mission_controller_lane_traffic',
        name='mission_controller_lane_traffic',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'lane_follow_max_vel': 0.10,
            'image_center': 500.0,
            'kp_angular': 0.0020,
            'turn_linear_vel': 0.08,
            'turn_angular_vel': 0.8,
            'turn_duration_seconds': 3.0,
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
        mission_controller,
    ])
