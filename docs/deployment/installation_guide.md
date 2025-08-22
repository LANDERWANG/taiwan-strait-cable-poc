# 安裝指南 - Taiwan Strait Cable PoC

## 系統需求

### 硬體需求
- **CPU**: Intel i7 或 AMD Ryzen 7 以上
- **記憶體**: 16GB RAM 以上 (推薦 32GB)
- **GPU**: NVIDIA RTX 3060 以上 (支援 CUDA 11.8+)
- **儲存空間**: 100GB 可用空間
- **網路**: 穩定的網路連線 (用於 Docker 映像檔下載)

### 軟體需求
- **作業系統**: Ubuntu 22.04/24.04 LTS
- **Docker**: 24.0+ 
- **Docker Compose**: 2.0+
- **Git**: 2.30+
- **NVIDIA Container Toolkit** (GPU 支援)

## 步驟 1: 系統準備

### 更新系統
```bash
sudo apt update && sudo apt upgrade -y
```

### 安裝基本工具
```bash
sudo apt install -y curl wget git vim tree htop
```

### 安裝 Docker
```bash
# 添加 Docker 官方 GPG 金鑰
curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /usr/share/keyrings/docker-archive-keyring.gpg

# 添加 Docker 倉庫
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/docker-archive-keyring.gpg] https://download.docker.com/linux/ubuntu $(lsb_release -cs) stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

# 安裝 Docker
sudo apt update
sudo apt install -y docker-ce docker-ce-cli containerd.io docker-compose-plugin

# 添加使用者到 docker 群組
sudo usermod -aG docker $USER
newgrp docker
```

### 安裝 NVIDIA Container Toolkit (GPU 支援)
```bash
# 添加 NVIDIA 倉庫
distribution=$(. /etc/os-release;echo $ID$VERSION_ID)
curl -s -L https://nvidia.github.io/nvidia-docker/gpgkey | sudo apt-key add -
curl -s -L https://nvidia.github.io/nvidia-docker/$distribution/nvidia-docker.list | sudo tee /etc/apt/sources.list.d/nvidia-docker.list

# 安裝 NVIDIA Container Toolkit
sudo apt update
sudo apt install -y nvidia-container-toolkit

# 重新啟動 Docker
sudo systemctl restart docker
```

## 步驟 2: 下載專案

```bash
# Clone 專案
git clone https://github.com/yourusername/taiwan-strait-cable-poc.git
cd taiwan-strait-cable-poc

# 檢查專案結構
tree -L 2
```

## 步驟 3: UNav-Sim 安裝

### 下載 Unreal Engine 5
```bash
# 需要 Epic Games 帳號
# 前往 https://www.unrealengine.com/download 下載 UE5

# 或使用命令行 (需要先登入 Epic Games)
git clone -b 5.1 https://github.com/EpicGames/UnrealEngine.git ~/UnrealEngine
cd ~/UnrealEngine
./Setup.sh
./GenerateProjectFiles.sh
make
```

### 下載 UNav-Sim
```bash
# Clone UNav-Sim
git clone https://github.com/open-airlab/UNav-Sim.git ~/UNav-Sim
cd ~/UNav-Sim

# 設定與編譯
./setup.sh
./build.sh
```

### 設定 AirSim
```bash
# 建立 AirSim 設定目錄
mkdir -p ~/Documents/AirSim

# 複製設定檔
cp config/airsim/settings.json ~/Documents/AirSim/
```

## 步驟 4: Docker 環境建置

### 建置開發環境
```bash
# 回到專案目錄
cd ~/taiwan-strait-cable-poc

# 建置 Docker 映像檔
docker-compose -f docker/docker-compose.dev.yml build

# 啟動開發環境
docker-compose -f docker/docker-compose.dev.yml up -d
```

### 驗證安裝
```bash
# 檢查容器狀態
docker-compose -f docker/docker-compose.dev.yml ps

# 進入開發容器
docker exec -it cable_poc_dev bash

# 在容器內檢查 ROS2
source /opt/ros/jazzy/setup.bash
ros2 --version
```

## 步驟 5: 工作區建置

### 在 Docker 容器內執行
```bash
# 進入容器
docker exec -it cable_poc_dev bash

# 建置工作區
cd /workspace
./scripts/setup/setup_workspace.sh

# 驗證建置
source install/setup.bash
ros2 pkg list | grep cable
```

## 步驟 6: 模型下載

### 下載預訓練模型 (如果可用)
```bash
# 在專案目錄
mkdir -p data/models

# 下載或放置訓練好的模型
# wget https://your-model-host.com/cable_segmentation.pt -O data/models/cable_segmentation.pt

# 或使用 placeholder 模型進行測試
echo "# Placeholder for cable detection model" > data/models/README.md
```

## 步驟 7: 測試安裝

### 測試 1: ROS2 節點
```bash
# 在容器內
source install/setup.bash

# 測試 AirSim 橋接 (需要 UNav-Sim 運行)
ros2 run airsim_ros2_bridge airsim_bridge_node.py

# 在另一個終端檢查 topics
ros2 topic list
```

### 測試 2: 合成資料生成
```bash
# 測試合成資料生成腳本
python3 scripts/synthetic_data/ue5_batch_capture.py --samples 10
```

### 測試 3: 完整系統
```bash
# 啟動完整模擬系統
ros2 launch cable_tracking_bringup full_simulation.launch.py

# 在另一個終端監控
ros2 topic echo /cable/detection
```

## 步驟 8: 開發環境設定

### VS Code 設定 (可選)
```bash
# 安裝 VS Code
wget -qO- https://packages.microsoft.com/keys/microsoft.asc | gpg --dearmor > packages.microsoft.gpg
sudo install -o root -g root -m 644 packages.microsoft.gpg /etc/apt/trusted.gpg.d/
sudo sh -c 'echo "deb [arch=amd64,arm64,armhf signed-by=/etc/apt/trusted.gpg.d/packages.microsoft.gpg] https://packages.microsoft.com/repos/code stable main" > /etc/apt/sources.list.d/vscode.list'
sudo apt update
sudo apt install code

# 安裝 ROS2 擴充套件
code --install-extension ms-iot.vscode-ros
code --install-extension ms-python.python
code --install-extension ms-vscode.cpptools
```

### ROS2 工具安裝
```bash
# 安裝 ROS2 開發工具
sudo apt install -y \
    ros-jazzy-rqt \
    ros-jazzy-rqt-common-plugins \
    ros-jazzy-rviz2 \
    ros-jazzy-plotjuggler-ros
```

## 疑難排解

### 常見問題

#### 1. Docker 權限問題
```bash
# 確認使用者在 docker 群組中
groups $USER

# 如果不在，請重新登入或執行
newgrp docker
```

#### 2. GPU 不被識別
```bash
# 檢查 NVIDIA 驅動
nvidia-smi

# 檢查 Docker GPU 支援
docker run --rm --gpus all nvidia/cuda:11.0-base nvidia-smi
```

#### 3. UNav-Sim 連線問題
```bash
# 檢查 AirSim 設定
cat ~/Documents/AirSim/settings.json

# 確認 UE5 場景已啟動
ps aux | grep Unreal
```

#### 4. ROS2 建置問題
```bash
# 清理並重新建置
cd /workspace
rm -rf build install log
colcon build --cmake-clean-cache
```

#### 5. 記憶體不足
```bash
# 檢查記憶體使用
free -h

# 限制 colcon 並行建置
colcon build --parallel-workers 2
```

### 日誌檢查

#### Docker 日誌
```bash
# 檢查容器日誌
docker-compose -f docker/docker-compose.dev.yml logs cable_poc_dev

# 即時監控
docker-compose -f docker/docker-compose.dev.yml logs -f
```

#### ROS2 日誌
```bash
# 檢查節點日誌
ros2 launch cable_tracking_bringup full_simulation.launch.py --screen

# 檢查特定節點
ros2 node info /cable_detector
```

## 性能優化

### GPU 記憶體優化
```bash
# 設定 TensorFlow GPU 記憶體成長
export TF_FORCE_GPU_ALLOW_GROWTH=true

# 設定 PyTorch CUDA 記憶體策略
export PYTORCH_CUDA_ALLOC_CONF=max_split_size_mb:512
```

### 系統調整
```bash
# 增加檔案描述符限制
echo "* soft nofile 65536" | sudo tee -a /etc/security/limits.conf
echo "* hard nofile 65536" | sudo tee -a /etc/security/limits.conf

# 設定 swappiness (SSD 用戶)
echo 'vm.swappiness=10' | sudo tee -a /etc/sysctl.conf
```

## 下一步

安裝完成後，請參考：
- [使用教學](tutorials/getting_started.md)
- [API 文件](api/README.md)
- [SOP 文件](sop/README.md)

如有問題，請查看 [疑難排解指南](troubleshooting.md) 或提交 [GitHub Issue](https://github.com/yourusername/taiwan-strait-cable-poc/issues)。