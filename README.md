# Taiwan Strait Underwater Cable Detection & Tracking PoC

## 專案概述

這是一個針對臺灣海峽海底電纜偵測與追蹤的概念驗證專案，使用 UNav-Sim (UE5 × AirSim) 進行模擬驗證，並提供可直接接軌海試的 ROS2 節點、合成資料產線與復網 SOP。

## 背景

近年臺灣周邊多起海底電纜受損事件（2023年馬祖兩條中斷；2025年澎湖外海事件），顯示此為即時的實務需求。本專案旨在建立完整的水下機器人海纜偵測與追蹤解決方案。

## 系統架構

```
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│   UNav-Sim      │    │   Perception    │    │   Navigation    │
│  (UE5+AirSim)   │───▶│ Cable Detection │───▶│ Path Following  │
└─────────────────┘    └─────────────────┘    └─────────────────┘
                                │                        │
                                ▼                        ▼
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│ Synthetic Data  │    │   Localization  │    │    Control      │
│   Generation    │    │   (VSLAM+EKF)   │    │  (NMPC+ROV)     │
└─────────────────┘    └─────────────────┘    └─────────────────┘
```

## 快速開始

### 環境需求

- Ubuntu 22.04/24.04
- ROS2 Jazzy/Iron/Humble
- Docker & Docker Compose
- NVIDIA GPU (RTX 建議) + CUDA
- UE5 + Epic Games 帳號

### 安裝指南

1. **Clone 專案**
```bash
git clone https://github.com/yourusername/taiwan-strait-cable-poc.git
cd taiwan-strait-cable-poc
```

2. **Docker 環境建置**
```bash
# 建置開發環境
docker-compose -f docker/docker-compose.dev.yml up -d

# 進入開發容器
docker exec -it cable_poc_dev bash
```

3. **ROS2 工作區建置**
```bash
# 在容器內執行
cd /workspace
./scripts/setup_workspace.sh
source install/setup.bash
```

4. **UNav-Sim 設定**
```bash
# 設定 AirSim
cp config/airsim/settings.json ~/Documents/AirSim/
```

### 執行模擬

1. **啟動 UNav-Sim (UE5 場景)**
```bash
# 在主機執行 UE5 Blocks 環境
cd ~/UNav-Sim/Unreal/Environments/Blocks
# 開啟 Blocks.uproject
```

2. **啟動 ROS2 系統**
```bash
# 在容器內執行
ros2 launch cable_tracking_bringup full_simulation.launch.py
```

3. **監控系統狀態**
```bash
# 可視化
rviz2 -d config/rviz/cable_tracking.rviz

# 監控 topics
ros2 topic echo /cable/detection
ros2 topic echo /navigation/status
```

## 核心功能模組

### 1. 感測器橋接 (`airsim_ros2_bridge`)
- AirSim 感測器資料轉換為 ROS2 messages
- 支援 RGB/Depth 相機、IMU、深度計
- 時間同步與座標系轉換

### 2. 海纜偵測 (`cable_perception`)
- 語意分割模型 (訓練於合成資料)
- 中心線抽取與追蹤點生成
- 置信度評估與失效偵測

### 3. 定位融合 (`localization_fusion`)
- Visual SLAM (ORB-SLAM3/Kimera)
- IMU/Depth/VSLAM 多感測器融合 (EKF)
- 姿態估計與漂移補償

### 4. 路徑規劃 (`navigation_planner`)
- 海纜中心線追蹤邏輯
- Cross-Track Error (XTE) 控制
- 動態障礙物迴避

### 5. 機器人控制 (`bluerov2_control`)
- 非線性模型預測控制 (NMPC)
- BlueROV2 Heavy 推進器控制
- 安全限制與故障保護

### 6. 合成資料產線 (`synthetic_data`)
- UE5 場景自動化擷取
- Domain Randomization (濁度/照度/海況)
- 自動標註生成 (mask/bbox/centerline)

## 復網 SOP

### 視覺中斷處理
1. **暫失狀態**: 以最近切線方向維持前行
2. **再辨識**: Template matching 搜尋海纜
3. **掃掠搜尋**: Lawn-mower 模式覆蓋搜尋

### 通訊中斷處理
1. **QoS 設定**: Reliable 控制 + Best-effort 影像
2. **網路切換**: Acoustic ↔ Wi-Fi/LTE 自動切換
3. **離線緩存**: ROS2 bag 關鍵資料備份

### 安全機制
- XTE/IMU 異常觸發保持深度
- 多次復位失敗觸發返航/上浮
- 電流/深度限幅保護

## 驗收指標

| 項目 | 指標 | 目標值 |
|------|------|--------|
| 偵測精度 | 海纜分割 mIoU | ≥ 0.60 |
| 重取得率 | 斷見後復原成功率 | ≥ 90% (< 5s) |
| 定位精度 | VSLAM ATE (50m 航段) | ≤ 0.5m |
| 追蹤精度 | XTE 均值/95%分位 | ≤ 0.5m / ≤ 0.8m |
| 系統韌性 | 濁度+30%/光照-50% | 維持穩定 |
| 即時性 | 端到端延遲 | ≤ 150ms |

## 專案結構

```
taiwan-strait-cable-poc/
├── README.md
├── docker/                     # Docker 環境
├── config/                     # 配置檔案
│   ├── airsim/
│   ├── rviz/
│   └── qos/
├── src/                        # ROS2 原始碼
│   ├── airsim_ros2_bridge/
│   ├── cable_perception/
│   ├── localization_fusion/
│   ├── navigation_planner/
│   ├── bluerov2_control/
│   └── cable_tracking_bringup/
├── scripts/                    # 工具腳本
│   ├── setup/
│   ├── synthetic_data/
│   └── evaluation/
├── launch/                     # Launch 檔案
├── test/                       # 測試檔案
├── docs/                       # 文件
│   ├── sop/
│   ├── api/
│   └── deployment/
└── data/                       # 資料集
    ├── synthetic/
    ├── models/
    └── calibration/
```

## 開發里程碑

- **M1** (2週): UNav-Sim 環境與 ROS2 橋接
- **M2** (2週): 合成資料 v0 + 分割 baseline
- **M3** (2週): 中心線追蹤 + pipe_follower
- **M4** (2週): VSLAM + EKF 融合 + NMPC 閉環
- **M5** (2週): 復網 SOP + 壓力測試
- **M6** (2週): 海試接軌版 + 文件完善

## 貢獻指南

1. Fork 本專案
2. 建立功能分支 (`git checkout -b feature/amazing-feature`)
3. 提交變更 (`git commit -m 'Add amazing feature'`)
4. 推送到分支 (`git push origin feature/amazing-feature`)
5. 開啟 Pull Request

## 授權

本專案採用 MIT 授權條款 - 詳見 [LICENSE](LICENSE) 檔案。

## 聯繫資訊

- 專案負責人: [LanderWang]
- Email: [lander0923@gmail.com]
- 專案連結: [https://github.com/yourusername/taiwan-strait-cable-poc](https://github.com/yourusername/taiwan-strait-cable-poc)

## 致謝

- [UNav-Sim](https://github.com/open-airlab/UNav-Sim) 團隊
- Microsoft AirSim 開發團隊
- ROS2 社群貢獻者