#!/usr/bin/env python3
"""
autorace_full.launch.py
一次啟動 AutoRace 比賽所需的全部節點:
  - 相機影像處理 (image_compensation, image_projection)
  - 車道偵測 (detect_lane)
  - 紅綠燈偵測 (detect_traffic_light)
  - 交通標誌偵測 (detect_sign / SIFT)
  - 自己寫的 mission_controller (狀態機)

使用方式:
  ros2 launch autorace_mission autorace_full.launch.py

注意:
  1. 在跑這個之前, 請先在另一台 terminal 跑:
       ros2 launch turtlebot3_bringup robot.launch.py
       ros2 launch turtlebot3_autorace_camera camera.launch.py
  2. 校準參數要先存好 (intrinsic + extrinsic + lane HSV)
  3. 預設 calibration_mode=False, 表示讀取已存好的參數而非開校準介面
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
        description='True 開校準視窗, False 直接用存好的參數跑比賽',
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

    # ---------- 4. 交通標誌偵測 (SIFT) ----------
    # 路口/左轉/右轉偵測 (使用官方 detect_sign.launch.py, 預設 mission=intersection)
    # 發佈到 /detect/traffic_sign (值: 1=路口, 2=左, 3=右)
    detect_sign = IncludeLaunchDescription(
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

    # 以下四個偵測節點各自發佈到獨立 topic, mission_controller 分別訂閱
    detect_construction_sign = Node(
        package='turtlebot3_autorace_detect',
        executable='detect_construction_sign',
        name='detect_construction_sign',
        output='screen',
        remappings=[
            ('/detect/image_input', '/camera/image_compensated'),
            ('/detect/image_input/compressed', '/camera/image_compensated/compressed'),
            ('/detect/traffic_sign', '/detect/construction_sign'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    detect_parking_sign = Node(
        package='turtlebot3_autorace_detect',
        executable='detect_parking_sign',
        name='detect_parking_sign',
        output='screen',
        remappings=[
            ('/detect/image_input', '/camera/image_compensated'),
            ('/detect/image_input/compressed', '/camera/image_compensated/compressed'),
            ('/detect/traffic_sign', '/detect/parking_sign'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    detect_level_crossing_sign = Node(
        package='turtlebot3_autorace_detect',
        executable='detect_level_crossing_sign',
        name='detect_level_crossing_sign',
        output='screen',
        remappings=[
            ('/detect/image_input', '/camera/image_compensated'),
            ('/detect/image_input/compressed', '/camera/image_compensated/compressed'),
            ('/detect/traffic_sign', '/detect/level_crossing_sign'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    detect_tunnel_sign = Node(
        package='turtlebot3_autorace_detect',
        executable='detect_tunnel_sign',
        name='detect_tunnel_sign',
        output='screen',
        remappings=[
            ('/detect/image_input', '/camera/image_compensated'),
            ('/detect/image_input/compressed', '/camera/image_compensated/compressed'),
            ('/detect/traffic_sign', '/detect/tunnel_sign'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ---------- 5. 你的主控制器 ----------
    mission_controller = Node(
        package='autorace_mission',
        executable='mission_controller',
        name='mission_controller',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # 各任務的可調參數,之後可以從 yaml 載入
            'lane_follow_max_vel': 0.18,
            'obstacle_trigger_distance': 0.35,
            'tunnel_trigger_distance': 0.50,
            'parking_dwell_seconds': 1.5,
            'total_time_limit_seconds': 300,  # 全能賽 5 分鐘
        }],
    )

    return LaunchDescription([
        declare_calibration,
        declare_sim_time,
        image_processing,
        detect_lane,
        detect_traffic_light,
        detect_sign,
        detect_construction_sign,
        detect_parking_sign,
        detect_level_crossing_sign,
        detect_tunnel_sign,
        mission_controller,
    ])
