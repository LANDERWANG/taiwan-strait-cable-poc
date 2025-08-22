# 復網標準作業程序 (SOP)

## 概述

本文件定義了臺灣海峽海底電纜偵測系統在視覺中斷或通訊中斷情況下的復網標準作業程序。

## 適用情境

### 視覺中斷情境
- 水下濁度突然增加
- 海纜被沉積物覆蓋
- 照明條件變化
- 相機故障或污損

### 通訊中斷情境
- ROS2 DDS 網路中斷
- Wi-Fi/LTE 信號中斷
- 聲學通訊設備故障
- 母船通訊系統故障

## 復網程序

### A. 視覺中斷處理

#### A1. 暫失狀態處理
**觸發條件**: 海纜偵測信心度 < 0.5 且持續 > 2 秒

**執行步驟**:
1. **維持最後已知方向**
   ```bash
   # 系統自動切換到暫失模式
   ros2 topic echo /cable/tracking_state
   # 確認狀態: mode = LOST
   ```

2. **降低航行速度**
   - 目標速度降至 0.3 m/s (原速度 50%)
   - 維持目標深度 ± 0.5m

3. **保持貼底高度控制**
   ```bash
   # 監控下視相機距離
   ros2 topic echo /camera/down/depth
   # 維持距海床 1-2 公尺
   ```

4. **啟動增強偵測模式**
   - 降低偵測門檻至 0.3
   - 增加影像處理增益
   - 啟用邊緣增強濾波器

#### A2. 再辨識程序
**觸發條件**: 暫失狀態持續 > 5 秒

**執行步驟**:
1. **Template Matching 搜尋**
   ```python
   # 使用最後已知海纜模板
   python3 scripts/recovery/template_search.py \
     --template /tmp/last_cable_template.png \
     --search_radius 100
   ```

2. **小視窗搜尋模式**
   - 在最後已知位置 ± 50 像素範圍內搜尋
   - 使用滑動視窗檢測

3. **多尺度檢測**
   - 調整檢測模型輸入尺寸：320x320, 640x640, 1280x1280
   - 合併多尺度結果

**成功條件**: 偵測信心度 > 0.4 且持續 > 1 秒
**失敗轉換**: 10 秒內未成功 → 進入 A3 掃掠搜尋

#### A3. 掃掠搜尋程序
**觸發條件**: 再辨識失敗或暫失狀態持續 > 15 秒

**執行步驟**:
1. **記錄當前位置**
   ```bash
   # 記錄搜尋起始點
   ros2 topic echo /odometry/filtered | head -n 1 > /tmp/search_origin.txt
   ```

2. **Lawn-mower 模式搜尋**
   ```bash
   # 啟動搜尋模式
   ros2 service call /navigation/start_search \
     cable_interfaces/srv/InitializeTracking \
     "{search_radius: 10.0}"
   ```

3. **搜尋參數**:
   - 搜尋範圍: 半徑 10 公尺
   - 搜尋速度: 0.2 m/s
   - 航線間距: 2 公尺
   - 深度變化: ± 1 公尺

4. **搜尋路徑**:
   ```
   起始點 → 向前 5m → 左轉 2m → 向後 10m → 右轉 2m → 向前 10m
   重複至覆蓋整個搜尋區域
   ```

**成功條件**: 偵測到海纜且信心度 > 0.5
**失敗轉換**: 30 分鐘搜尋無結果 → 觸發人工介入

### B. 通訊中斷處理

#### B1. DDS 網路診斷
**觸發條件**: ROS2 節點間通訊中斷 > 5 秒

**診斷步驟**:
1. **檢查 DDS 連線狀態**
   ```bash
   # 檢查 ROS2 daemon
   ros2 daemon status
   
   # 檢查節點清單
   ros2 node list
   
   # 檢查主題連線
   ros2 topic info /cable/detection
   ```

2. **網路介面檢查**
   ```bash
   # 檢查網路介面狀態
   ip addr show
   
   # 檢查路由表
   ip route show
   
   # 測試連線
   ping -c 3 192.168.1.1
   ```

3. **DDS Discovery 重置**
   ```bash
   # 重啟 ROS2 daemon
   ros2 daemon stop
   ros2 daemon start
   
   # 設定 Discovery Server (如果使用)
   export ROS_DISCOVERY_SERVER=192.168.1.100:11811
   ```

#### B2. QoS 策略調整
**觸發條件**: 網路不穩定但未完全中斷

**調整步驟**:
1. **關鍵控制通道設定**
   ```yaml
   # 修改 QoS 設定
   reliability: RELIABLE
   durability: TRANSIENT_LOCAL
   history: KEEP_LAST
   depth: 10
   ```

2. **影像資料通道調整**
   ```yaml
   # 降低影像品質以減少頻寬
   reliability: BEST_EFFORT
   history: KEEP_LAST
   depth: 1
   ```

3. **優先順序設定**
   - 最高優先: 控制指令 (`/cmd_vel`)
   - 高優先: 導航狀態 (`/navigation/status`)
   - 中優先: 海纜偵測 (`/cable/detection`)
   - 低優先: 影像資料 (`/camera/*/image_raw`)

#### B3. 網路切換程序
**觸發條件**: 主要通訊鏈路中斷 > 10 秒

**切換序列**:
1. **Wi-Fi → LTE 切換**
   ```bash
   # 檢查 LTE 連線
   mmcli -L
   
   # 啟動 LTE 連線
   nmcli connection up lte-backup
   
   # 更新 ROS_DOMAIN_ID
   export ROS_DOMAIN_ID=43
   ```

2. **LTE → 聲學通訊切換**
   ```bash
   # 啟動聲學數據機
   ros2 run acoustic_modem modem_node \
     --config config/acoustic_modem.yaml
   
   # 調整資料傳輸速率
   export ACOUSTIC_BAUDRATE=1200
   ```

3. **緊急上浮模式**
   - 如果所有通訊方式都失效
   - 自動上浮至 GPS 接收深度 (-1m)
   - 重建衛星通訊連線

#### B4. Store-and-Forward 機制
**目的**: 在通訊中斷期間保存關鍵資料

**執行步驟**:
1. **啟動本地記錄**
   ```bash
   # 記錄關鍵 topics
   ros2 bag record \
     /odometry/filtered \
     /cable/detection \
     /navigation/status \
     /control/thruster_command \
     -o /tmp/emergency_recording
   ```

2. **壓縮與快取**
   ```bash
   # 壓縮錄製資料
   rosbag compress /tmp/emergency_recording
   
   # 設定自動上傳（恢復連線時）
   echo "/tmp/emergency_recording" >> /tmp/upload_queue.txt
   ```

3. **通訊恢復後上傳**
   ```bash
   # 檢測通訊恢復
   ping -c 1 8.8.8.8 && {
     # 上傳緩存資料
     rsync -avz /tmp/emergency_recording/ \
       user@data-server:/backup/mission_$(date +%Y%m%d)/
   }
   ```

### C. 安全機制與人工介入

#### C1. 安全限制觸發條件
- **位置偏差**: XTE > 2.0 公尺
- **深度異常**: 偏離目標深度 > 3.0 公尺
- **姿態異常**: Roll/Pitch > 30 度
- **電流異常**: 推進器電流 > 80% 額定值
- **通訊完全中斷**: > 60 秒無任何通訊

#### C2. 緊急程序
**保持深度模式**:
```bash
# 停止所有水平運動
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  "{linear: {x: 0, y: 0, z: 0}, angular: {x: 0, y: 0, z: 0}}"

# 啟動深度保持
ros2 service call /control/emergency_hover std_srvs/Trigger
```

**緊急上浮程序**:
```bash
# 緊急上浮至安全深度
ros2 service call /control/emergency_surface \
  cable_interfaces/srv/EmergencySurface \
  "{target_depth: -1.0, ascent_rate: 0.5}"
```

#### C3. 人工介入標準
**立即介入條件**:
- 多次復位失敗 (> 3 次)
- 安全系統觸發
- 環境條件惡化 (能見度 < 1m)
- 設備故障指示

**介入方式**:
1. **遠端接管**
   ```bash
   # 切換到手動控制模式
   ros2 service call /control/set_manual_mode std_srvs/SetBool \
     "{data: true}"
   ```

2. **返航指令**
   ```bash
   # 自動返航
   ros2 service call /navigation/return_to_base \
     geometry_msgs/PoseStamped \
     "{pose: {position: {x: 0, y: 0, z: -1}}}"
   ```

## 復網驗證程序

### 視覺復網驗證
1. **偵測穩定性檢查**
   - 連續 10 秒偵測信心度 > 0.6
   - XTE 變化 < 0.1 m/s

2. **追蹤品質評估**
   ```bash
   # 檢查追蹤品質指標
   ros2 topic echo /cable/tracking_state
   ```

### 通訊復網驗證
1. **連線品質測試**
   ```bash
   # 網路延遲測試
   ros2 run network_tools latency_test.py
   
   # 頻寬測試
   ros2 run network_tools bandwidth_test.py
   ```

2. **資料完整性檢查**
   ```bash
   # 檢查遺失的資料包
   ros2 topic hz /cable/detection
   ros2 topic hz /odometry/filtered
   ```

## 記錄與報告

### 事件記錄格式
```json
{
  "timestamp": "2024-01-15T14:30:00Z",
  "event_type": "視覺中斷",
  "trigger_condition": "偵測信心度 < 0.5",
  "duration": "45 秒",
  "recovery_method": "template_matching",
  "success": true,
  "notes": "濁度增加導致短期視覺中斷"
}
```

### 自動報告生成
```bash
# 生成復網報告
python3 scripts/reporting/generate_reconnection_report.py \
  --log-dir /tmp/mission_logs \
  --output reconnection_report_$(date +%Y%m%d).pdf
```

## 定期維護與訓練

### 系統維護
- **每週**: 模型性能評估
- **每月**: 通訊設備檢查
- **每季**: 復網程序演練

### 操作員訓練
- **基礎訓練**: 系統操作與監控
- **進階訓練**: 故障診斷與復網程序
- **緊急訓練**: 危機處理與人工介入

## 持續改進

### 性能指標監控
- 復網成功率: 目標 > 95%
- 平均復網時間: 目標 < 30 秒
- 人工介入率: 目標 < 5%

### 程序優化
- 定期檢討復網失敗案例
- 更新機器學習模型
- 改進搜尋算法效率
- 優化通訊協定

---

**注意事項**:
- 本 SOP 應與海上作業安全規定一併實施
- 所有復網操作須記錄並定期檢討
- 遇到未涵蓋情況時，優先考慮人員與設備安全