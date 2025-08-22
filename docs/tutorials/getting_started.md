# 快速開始指南

本指南將幫助您快速設置和運行臺灣海峽海底電纜偵測與追蹤系統。

## 先決條件

在開始之前，請確保您已完成：
- [安裝指南](../deployment/installation_guide.md) 中的所有步驟
- UNav-Sim 已正確安裝並可運行
- Docker 環境已準備就緒

## 第一步：驗證安裝

### 檢查 Docker 環境
```bash
# 確認容器正在運行
docker-compose -f docker/docker-compose.dev.yml ps

# 應該看到 cable_poc_dev 容器狀態為 "Up"
```

### 檢查 ROS2 工作區
```bash
# 進入開發容器
docker exec -it cable_poc_dev bash

# 檢查工作區
cd /workspace
source install/setup.bash

# 列出可用的包
ros2 pkg list | grep cable
```

您應該看到以下包：
- `cable_interfaces`
- `airsim_ros2_bridge`
- `cable_perception`
- `navigation_planner`
- `bluerov2_control`
- `cable_tracking_bringup`

## 第二步：啟動 UNav-Sim

### 開啟 UE5 環境
```bash
# 在主機上（不是 Docker 容器內）
cd ~/UNav-Sim/Unreal/Environments/Blocks

# 使用 UE5 開啟 Blocks.uproject
# 或者如果設置了命令行，可以使用：
# ~/UnrealEngine/Engine/Binaries/Linux/UE4Editor Blocks.uproject
```

### 確認 AirSim 連線
```bash
# 在容器內測試連線
python3 -c "
import airsim
client = airsim.MultirotorClient()
client.confirmConnection()
print('AirSim 連線成功！')
"
```

## 第三步：運行基本測試

### 測試 1：AirSim 橋接
```bash
# 在容器內
source install/setup.bash

# 啟動 AirSim 橋接節點
ros2 run airsim_ros2_bridge airsim_bridge_node.py
```

在另一個終端檢查發布的主題：
```bash
# 開啟新終端並進入容器
docker exec -it cable_poc_dev bash
source install/setup.bash

# 檢查可用主題
ros2 topic list

# 您應該看到：
# /camera/front/image_raw
# /camera/down/image_raw
# /camera/front/depth
# /imu/data
# /odometry/airsim
```

檢查影像資料：
```bash
# 查看前方相機影像（需要 X11 轉發）
ros2 run rqt_image_view rqt_image_view /camera/front/image_raw
```

### 測試 2：感知系統
```bash
# 停止之前的節點 (Ctrl+C)

# 啟動僅感知系統
ros2 launch cable_tracking_bringup perception_only.launch.py
```

檢查海纜偵測：
```bash
# 在新終端
ros2 topic echo /cable/detection

# 您應該看到 CableDetection 訊息
```

### 測試 3：完整系統
```bash
# 停止之前的啟動檔

# 啟動完整系統
ros2 launch cable_tracking_bringup full_simulation.launch.py
```

## 第四步：監控系統狀態

### 使用 RViz 可視化
```bash
# RViz 應該自動啟動，如果沒有：
rviz2 -d src/cable_tracking_bringup/rviz/cable_tracking.rviz
```

在 RViz 中您應該看到：
- 機器人模型和座標系
- 前方相機影像
- 海纜偵測結果
- 導航目標點

### 監控關鍵主題
```bash
# 在不同終端監控各個主題

# 1. 海纜偵測狀態
ros2 topic echo /cable/detection

# 2. 導航狀態
ros2 topic echo /navigation/status

# 3. 控制指令
ros2 topic echo /cmd_vel

# 4. 機器人位置
ros2 topic echo /odometry/filtered
```

### 使用 rqt 工具
```bash
# 啟動 rqt 多功能工具
rqt

# 推薦插件：
# - Topic Monitor: 監控主題發布頻率
# - Plot: 繪製數值數據
# - Image View: 查看影像
# - Node Graph: 查看節點連接圖
```

## 第五步：測試海纜追蹤

### 手動設置海纜場景
在 UNav-Sim 中：
1. 確保場景中有海底電纜模型
2. 將 BlueROV2 放置在海纜附近
3. 調整相機視角以看到海纜

### 觀察追蹤行為
```bash
# 監控追蹤狀態
ros2 topic echo /cable/tracking_state

# 您應該看到狀態變化：
# SEARCHING -> FOLLOWING (當偵測到海纜)
```

### 檢查控制響應
```bash
# 監控速度指令
ros2 topic echo /cmd_vel

# 觀察：
# - linear.x: 前進速度
# - linear.y: 側向修正
# - linear.z: 深度控制
# - angular.z: 偏航修正
```

## 第六步：數據收集與分析

### 記錄測試數據
```bash
# 記錄測試軌跡
ros2 bag record \
  /camera/front/image_raw \
  /cable/detection \
  /odometry/filtered \
  /navigation/status \
  -o test_run_$(date +%Y%m%d_%H%M)
```

### 分析性能
```bash
# 查看記錄的數據
ros2 bag info test_run_*.bag

# 播放記錄的數據
ros2 bag play test_run_*.bag
```

### 生成測試報告
```bash
# 運行評估腳本
python3 scripts/evaluation/analyze_performance.py \
  --bag-file test_run_*.bag \
  --output test_report.pdf
```

## 故障排除

### 常見問題

#### 1. AirSim 連線失敗
```bash
# 檢查 AirSim 是否運行
ps aux | grep Unreal

# 檢查網路連線
telnet localhost 41451

# 重置 AirSim 設定
rm -rf ~/Documents/AirSim/settings.json
cp config/airsim/settings.json ~/Documents/AirSim/
```

#### 2. 海纜偵測失敗
```bash
# 檢查模型是否存在
ls -la data/models/

# 降低偵測門檻
ros2 param set /cable_detector confidence_threshold 0.3

# 檢查影像品質
ros2 topic echo /camera/front/image_raw | head -5
```

#### 3. 導航不響應
```bash
# 檢查節點狀態
ros2 node list
ros2 node info /cable_follower

# 檢查參數設置
ros2 param list /cable_follower
```

#### 4. RViz 顯示問題
```bash
# 檢查 X11 轉發
echo $DISPLAY

# 重置 RViz 設定
rm -rf ~/.rviz2
```

### 調試工具

#### 啟用調試模式
```bash
# 設置調試等級
export ROS_LOG_LEVEL=DEBUG

# 啟動時啟用更詳細的輸出
ros2 launch cable_tracking_bringup full_simulation.launch.py --screen
```

#### 使用 ROS2 調試工具
```bash
# 檢查節點圖
ros2 run rqt_graph rqt_graph

# 監控系統資源
ros2 run rqt_top rqt_top

# 檢查變換樹
ros2 run tf2_tools view_frames.py
```

## 下一步

成功運行基本系統後，您可以：

1. **自定義配置**：修改 `config/` 目錄中的參數文件
2. **訓練模型**：使用合成數據生成工具訓練海纜偵測模型
3. **性能調優**：調整控制參數以優化追蹤性能
4. **海試準備**：參考[海試部署指南](../deployment/sea_trial_guide.md)

### 推薦閱讀
- [API 文檔](../api/README.md)
- [復網 SOP](../sop/reconnection_procedures.md)
- [性能調優指南](performance_tuning.md)
- [故障排除指南](../deployment/troubleshooting.md)

## 獲得幫助

如果遇到問題：
1. 檢查 [故障排除指南](../deployment/troubleshooting.md)
2. 查看 [GitHub Issues](https://github.com/yourusername/taiwan-strait-cable-poc/issues)
3. 聯繫開發團隊

祝您使用愉快！🚀