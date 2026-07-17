# autorace_mission

AutoRace 全能賽自製主控制器套件 (ROS 2 Jazzy)。

## 安裝

把整個資料夾複製到你的 workspace src 目錄下:

```bash
cp -r autorace_mission ~/turtlebot3_ws/src/
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select autorace_mission
source install/setup.bash
```

## 執行順序

開三個 terminal,每個都先 source 環境:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=30   # SBC 和 Remote PC 要設一樣
```

### Terminal 1 - SBC (SSH)
```bash
ros2 launch turtlebot3_bringup robot.launch.py
```

### Terminal 2 - SBC (另開一個 SSH)
```bash
ros2 launch turtlebot3_autorace_camera camera.launch.py
```

### Terminal 3 - Remote PC
```bash
ros2 launch autorace_mission autorace_full.launch.py
```

這一個指令會把以下節點全部叫起來:
1. `extrinsic_camera_calibration` (鳥瞰圖)
2. `detect_lane` (車道偵測)
3. `detect_traffic_light` (紅綠燈偵測)
4. `detect_sign` (SIFT 標誌辨識)
5. `mission_controller` (主控狀態機)

## 校準模式 (調 HSV 用)

```bash
ros2 launch autorace_mission autorace_full.launch.py calibration_mode:=True
```

## 除錯

看當前狀態機在哪一關:
```bash
ros2 topic echo /mission/state
```
數字對應 `MissionState` enum (0=IDLE, 1=TRAFFIC_LIGHT, 2=LANE_FOLLOW, 3=INTERSECTION, 4=OBSTACLE, 5=PARKING, 6=LEVEL_CROSSING, 7=TUNNEL, 8=FINISHED)。

看 cmd_vel 有沒有發出去:
```bash
ros2 topic echo /control/cmd_vel
```

看 detect 節點輸出:
```bash
ros2 topic echo /detect/traffic_light
ros2 topic echo /detect/traffic_sign
ros2 topic echo /detect/lane
```

## 要調整的地方 (幾乎一定要)

`mission_controller.py` 裡的這些常數最容易需要根據實際場地微調:
- `lane_follow_max_vel` (預設 0.18 m/s) — 太快會衝出彎道
- `obstacle_trigger_distance` (預設 0.35 m) — LiDAR 多遠開始閃障礙
- `parking_dwell_seconds` (預設 1.5 s) — 規則要求至少 1 秒
- `find_empty_parking_side` 裡的 `threshold` (預設 0.40 m)
- `do_tunnel` 裡的 P 增益 `1.5` 和 `front < 0.20` 的牆面距離

`do_intersection` 目前是「依賴官方 detect_lane 自然走正確分支」+「8 秒超時」的偷懶寫法。如果實測左右轉判斷不準,要在這裡加更主動的轉向邏輯。

## 各 detect topic 的數值約定

ROBOTIS 官方 `turtlebot3_autorace_detect` 套件發佈的數值對照(請以你版本的原始碼為準,有變動的話改 `mission_controller.py` 上方的常數):

| topic | 數值 | 意義 |
|---|---|---|
| `/detect/traffic_light` | 1/2/3 | 紅/黃/綠 |
| `/detect/traffic_sign` | 1 | intersection |
| | 2/3 | left/right |
| | 4 | construction (避障) |
| | 5 | parking |
| | 6 | level crossing |
| | 7 | tunnel |
| | 8 | stop |
