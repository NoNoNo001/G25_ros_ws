# G25 ROS2 Workspace

校内案内ロボットG25用のROS 2ワークスペースです。CAN通信、BLE入力、ジョイスティック変換などを含みます。

## 機能

- CANフレームの送受信（SocketCAN ↔ ROS 2）
- BLE入力をTwistに変換して`/cmd_vel`へ配信
- ジョイスティック入力をTwistに変換
- 速度・位置・加速度の軌道可視化
- systemdサービスによるCAN/GPIO初期化

## ディレクトリ構成

- [ble_server](ble_server) - BLEサーバー（Node.js）
- [src/can_interface](src/can_interface) - CANインターフェースノード
- [src/can_msgs](src/can_msgs) - CANメッセージ定義
- [src/ble_controller](src/ble_controller) - BLE → Twist 変換ノード
- [src/debug_tools/joy_controller](src/debug_tools/joy_controller) - Joy → Twist
- [src/debug_tools/jerk_trajectory_controller](src/debug_tools/jerk_trajectory_controller) - 軌道可視化
- [systemd](systemd) - systemdサービス
- [src/urg_node2](src/urg_node2/) - LiDARドライバー[北陽電機公式のROS 2ノード urg_node2 でURGを動かす](https://qiita.com/porizou1/items/c827fc8ae03ae6c7a80d)

## 必要要件

- ROS 2 Humble
- Node 24.11.1 (BLEサーバー用)
- CAN対応デバイス(Raspberry Pi内蔵CAN、CANable2など)

## ビルド

```bash
colcon build --symlink-install
```

## 依存関係インストール

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y 
```

```bash
cd ble_server
npm install
cd ..
```

また、ble_server実行のため、以下のコマンドを実行してください
```bash
sudo setcap cap_net_raw+eip $(eval readlink -f `which node`)
```

## CAN/GPIO設定
### Raspberry Piの場合

1. サービスをインストール:

```bash
./install_services.sh
```

2. サービス起動（自動起動設定済み）:

```bash
sudo systemctl start can-setup.service
```

3. ログ確認

```bash
sudo systemctl status can-setup.service
sudo journalctl -u can-setup.service -f
```

### 他の環境の場合
CANable2などのデバイスを使用する場合、適宜CANインターフェースを設定してください。
``` bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
sudo ip link set can0 txqueuelen 1000
```

参考: [CANable 2.0で高速can通信 with ROS 2](https://qiita.com/kzs321kzs/items/463f1b1ce21877e8b4b6)

## 実行方法

### 環境セットアップ

```bash
source install/setup.bash
```

### CANインターフェース

```bash
ros2 run can_interface can_interface_node
```

CANフレーム送信:

```bash
ros2 topic pub /can_tx can_msgs/msg/Frame "{id: 100, is_extended: false, is_remote: false, length: 2, data: [255, 255, 0, 0, 0, 0, 0, 0]}" -1
```

CANフレーム受信確認:

```bash
ros2 topic echo /can_rx
```

### BLEコントローラ

1. BLEサーバー起動:

```bash
node ble_server/ble_server.js
```

2. ROS 2ノード起動:

```bash
ros2 run ble_controller ble_controller_node
```

### ジョイスティック → Twist

1. コントローラー → joy

```bash
ros2 run joy joy_node
```

2. joy → Twist

```bash
ros2 run joy_controller joy_to_twist
```

### 軌道可視化

```bash
ros2 run jerk_trajectory_controller visualize_trajectory.py
```

### LiDAR

```bash
sudo chmod 777 /dev/ttyACM0
ros2 launch urg_node2 urg_node2.launch.py
//ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file /home/isami/robocup/G25_ros_ws/src/nav2/config/my_slam_config.yaml
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file /home/isami/robocup/G25_ros_ws/src/nav2/config/my_slam_config.yaml -r scan:=/filtered_scan
rviz2
ros2 launch robot_description  rsp.launch.py
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=False params_file:=./src/nav2/config/nav2_config.yaml
```

### nav2 install

```bash
sudo apt install ros-humble-nav2-graceful-controller
```

### Simulation (Gazebo)

```bash
# nav2
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:=./src/nav2/config/nav2_config_nav_dwb.yaml
# simulation環境（slam）
ros2 launch G25_bringup simulation.launch.py world_name:=corridor_right_1.5
# simulation環境（amcl）
ros2 launch G25_bringup simulation.launch.py world_name:=corridor_right_1.2 use_slam:=false
# 地図変更
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: './src/nav2/maps/corridor_1.2.yaml'}"
```
rviz2のFixedFrameをmapにする

### 実機

```bash
ros2 launch G25_bringup slam.launch.py
ros2 run can_interface can_interface_node
ros2 launch urg_node2 urg_node2.launch.py
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=False params_file:=./src/nav2/config/nav2_config.yaml
# 地図保存
ros2 run nav2_map_server map_saver_cli -f ./src/nav2/maps/name
```

[北陽電機公式のROS 2ノード urg_node2 でURGを動かす](https://qiita.com/porizou1/items/c827fc8ae03ae6c7a80d)

### LiDAR log

```bash
# ログ再生
ros2 run lidar_logger csv_to_rviz_node
# ログ取得
ros2 run lidar_logger lidar_logger_node
# 再生
ros2 bag play directory_name --clock
ros2 launch G25_bringup slam.launch.py use_sim:=true
# 録画
ros2 bag record /scan /odom /tf /tf_static

```

### rviz config
gitで管理しないほうがいいかも

## トピック

- `/can_rx` - 受信CANフレーム（Publisher）
- `/can_tx` - 送信CANフレーム（Subscriber）
- `/cmd_vel` - 速度指令（Publisher）
- `joy` - ジョイスティック入力（Subscriber）

## パラメータ

- `interface`（can_interface）: CANインターフェース名（デフォルト: "can0"）
- `max_linear_speed`（joy_controller）: 直進最大速度
- `max_angular_speed`（joy_controller）: 旋回最大速度

## 注意

- CAN/GPIO操作にはroot権限が必要です。
- BLEサーバー実行にはNode.jsが必要です。