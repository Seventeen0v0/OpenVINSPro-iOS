# OpenVINS Pro (iPhone 15 Pro)

面向 **iPhone 15 Pro（A17 Pro）** 的原生 **OpenVINS 单目视觉惯性里程计（MSCKF + SLAM）** iOS 应用，内置完整的 **4 阶段离线标定向导**、**原生 SceneKit 3D 轨迹可视化**、**局域网实时 Web 控制台（端口 `8088`）**、**历史轨迹回放**以及 **TUM / EuRoC 数据导出**。

---

## 核心特性

1. **专为 iPhone 15 Pro 硬件调优的传感器驱动**
   - 默认采用 **0.5× 超广角镜头**（无光学防抖 OIS、视场大、视差强，大幅降低 VIO 丢追概率），也支持切换至 **1× 广角主摄**（关闭视频防抖 + 锁定对焦）。
   - 统一使用 Apple Mach 单调时钟：相机采用 **曝光中点时间戳**（`PTS + 0.5 × exposureDuration`），自动提取 Apple 出厂 `kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix`。
   - CoreMotion `100 Hz` 原始加速度计 + 陀螺仪，自动将 Apple `-g` 加速度符号转换为 OpenVINS 比力 `+g` 约定，并与陀螺仪插值对齐。
2. **原生 C++17 静态链接官方 OpenVINS (`rpng/open_vins`)**
   - 直接在设备端运行完整 `ov_msckf::VioManager`（RK4 + FEJ + KLT + CLAHE + ZUPT + 在线时间偏移 `td` / 外参 / 内参微调）。
   - 零云端依赖，完整离线运行，支持实时输出 TUM 轨迹与可选 EuRoC (`mav0/`) 数据集录制。
3. **内置 4 阶段全流程标定向导（App 内直接完成，无需电脑跑 Kalibr）**
   - **第 1 步 · 静态 IMU 标定**：陀螺静态零偏 + 重叠 Allan 方差（OADEV）计算白噪声密度与随机游走，自动 5× 膨胀写入 `kalibr_imu_chain.yaml`。
   - **第 2 步 · 6 面手工加速度计标定**：自动检测 `+Z/-Z/+Y/-Y/+X/-X` 静止面，30 步 Gauss-Newton 联合求解 3 轴加速度零偏与尺度因子。
   - **第 3 步 · 相机内参与畸变标定**：棋盘格亚像素自动抓拍 20 帧解算针孔内参 + `radtan` 畸变，同时支持一键写入 Apple 出厂内参。
   - **第 4 步 · 相机–IMU 旋转外参 `T_imu_cam` 与软件时偏 `td` 标定**：手持三轴旋转 16 秒，基于 KLT 光流旋转角速度 + 陀螺仪互相关时偏搜索（`±150ms` 0.5ms 网格 + 抛物线插值）+ 鲁棒 SVD（Wahba）求解 `T_imu_cam` 与 `timeshift_cam_imu`。
4. **双端实时可视化**
   - **iPhone 原生界面**：SwiftUI + SceneKit 3D/XY/XZ 轨迹与 3D SLAM 点云 + 迷你 iPhone 6-DoF 姿态模型 + KLT 特征画面 + 历史回放 + 一键 AirDrop/导出 TUM。
   - **局域网 PC 网页端**：App 内置原生 `Network.framework` HTTP/MJPEG 服务器（端口 `8088`），手机与电脑连入同一 Wi-Fi 后，在电脑浏览器打开 App 顶部显示的 `http://<iPhone_IP>:8088` 即可实时控制开始/结束并查看大屏 3D 轨迹、6-DoF 位姿与特征画面。

---

## Windows 零 Mac 编译并安装到 iPhone 15 Pro 指南

本项目自带完整的 **GitHub Actions macOS 云端自动编译流水线**（`.github/workflows/build-ios-ipa.yml`），在 Windows 上无需 Mac 即可产出未签名的 ARM64 `.ipa` 安装包：

### 第 1 步：推送代码到 GitHub
在 Windows PowerShell 中进入本目录并推送到你的 GitHub 仓库（公开或私有仓库均可）：
```powershell
cd C:\Users\ADMIN\.gemini\antigravity\scratch\OpenVINSPro-iOS
git init
git add .
git commit -m "Initial OpenVINSPro iOS app"
git branch -M main
git remote add origin https://github.com/<你的用户名>/OpenVINSPro-iOS.git
git push -u origin main
```

### 第 2 步：在 GitHub Actions 自动编译并下载 `.ipa`
1. 打开 GitHub 仓库 → **Actions** 标签页 → 选择 **Build OpenVINSPro iOS IPA (iPhone 15 Pro)**。
2. 首次运行会自动编译静态 ARM64 依赖（Eigen 3.4.0、Boost 1.85.0、Ceres 2.1.0、OpenCV 4.10.0、官方 OpenVINS）并缓存（首次约 15–25 分钟，后续修改代码增量编译仅约 2–4 分钟）。
3. 编译完成后，在本次运行页面的 **Artifacts** 区域下载 **`OpenVINSPro-iPhone15Pro-unsigned-ipa`**，解压得到 `OpenVINSPro-iPhone15Pro-unsigned.ipa`。

### 第 3 步：在 Windows 上侧载安装到 iPhone 15 Pro
推荐使用 **Sideloadly**（Windows 免费，只需普通 Apple ID）：
1. 在 Windows 安装并打开 [Sideloadly](https://sideloadly.io/)（以及 Apple 官方 iTunes / iCloud 非微软商店版）。
2. 用 USB-C 数据线连接 iPhone 15 Pro 并点击手机上的“信任此电脑”。
3. 将 `OpenVINSPro-iPhone15Pro-unsigned.ipa` 拖入 Sideloadly，输入你的 Apple ID，点击 **Start** 签名并安装。
4. 安装完成后，在 iPhone 15 Pro 打开：
   - **设置 → 通用 → VPN 与设备管理** → 信任你的开发者证书。
   - **设置 → 隐私与安全性 → 开发者模式** → 开启并按提示重启手机（iOS 16+ 首次侧载需要）。

> 也可以直接用 **AltStore / SideStore** 导入 `.ipa` 实现局域网自动续签。

---

## 首次使用标定流程建议

打开 App 后，进入底部 **「标定向导」** 标签页（默认 `0.5× 超广角`）：

1. **静态 IMU（约 30–60 秒）**：将 iPhone 平放于稳固桌面不要碰触，点击开始。
2. **6 面加速度计（约 30 秒）**：依次将手机屏幕朝上/朝下、四个边框平稳立放在桌面/直角靠垫上，每个面保持 3 秒自动变绿锁存。
3. **相机内参**：
   - 推荐：用电脑/平板显示一张 `8×6` 内角点棋盘格，对准后从不同角度和画面四角自动抓拍 20 帧（重投影误差一般 `< 0.5 px`）。
   - 快速体验：可先点一下棋盘格标定让相机启动获取出厂矩阵，停止后点击 **「用 Apple 出厂内参」**。
4. **相机–IMU 外参 & 时偏 `td`（16 秒）**：对准 1–2 米外纹理丰富的书架/桌面，尽量原地做平稳的 Pitch / Yaw / Roll 三轴旋转，等待 `r >= 0.85` 写入完成。

完成后切回 **「实时 VIO」** 标签页：
- 点击 **「开始 VIO」**，先保持手机静止约 **1.5–2 秒** 等待顶部状态变为绿色 **「实时跟踪」**，然后即可平滑移动观察 3D 轨迹与 SLAM 点云。
- 点击顶部右上角 `http://<IP>:8088` 胶囊可复制网址，在电脑浏览器打开实时监控。

---

## 本地 macOS 编译说明（如果你也有 Mac）

```bash
brew install cmake ninja xcodegen
chmod +x scripts/build_deps_ios.sh
./scripts/build_deps_ios.sh
xcodegen generate
open OpenVINSPro.xcodeproj
```
在 Xcode 中选择你的 Apple 账号 Signing Team，连接 iPhone 15 Pro，选择 `Release` Scheme 编译运行即可（建议务必使用 `Release` 以启用 `-O3` 优化）。

---

## 目录结构

```text
OpenVINSPro-iOS/
├── .github/workflows/build-ios-ipa.yml   # GitHub Actions 无 Mac 云端构建 IPA
├── project.yml                           # XcodeGen 工程描述文件
├── scripts/build_deps_ios.sh             # ARM64 iOS 静态库编译脚本 (Eigen/Boost/Ceres/OpenCV/OpenVINS)
└── OpenVINSPro/
    ├── Info.plist                        # 相机/IMU/本地网络/文件共享权限
    ├── Bridge/                           # Objective-C++ 桥接层 (OVBridge.h / .mm)
    ├── Cpp/                              # 纯 C++17 OpenVINS 引擎与 4 阶段标定求解器
    ├── Resources/web_ui.html             # 局域网 8088 离线实时 Web 监控页面
    └── Sources/
        ├── OpenVINSProApp.swift          # App 入口与屏幕常亮管理
        ├── Core/                         # CalibrationStore.swift & VIOSessionController.swift
        ├── Sensors/                      # SensorManager.swift (AVFoundation + CoreMotion)
        ├── Web/                          # LANWebServer.swift (Network.framework HTTP/MJPEG)
        └── UI/                           # LiveVIOView / TrajectorySceneView / CalibrationWizardView / ReplayView
```
