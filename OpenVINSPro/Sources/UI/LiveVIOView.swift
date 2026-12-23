import SwiftUI
import UIKit

struct LiveVIOView: View {
    @EnvironmentObject var controller: VIOSessionController

    @State private var viewMode: TrajectoryViewMode = .free3D
    @State private var showSlamPoints: Bool = true
    @State private var followPose: Bool = false
    @State private var resetCamToken: Int = 0
    @State private var camRotDeg: Double = 90.0
    @State private var copiedBanner: Bool = false

    private var isLive: Bool { controller.mode == .liveVIO }
    private var isBusyOther: Bool { controller.mode != .idle && controller.mode != .liveVIO }

    private var statusColor: Color {
        if !isLive { return .gray }
        return controller.isInitialized ? Color(red: 0.13, green: 0.77, blue: 0.37) : Color(red: 0.96, green: 0.62, blue: 0.04)
    }

    private var statusLabel: String {
        if isBusyOther { return "标定中" }
        if !isLive { return "待机" }
        return controller.isInitialized ? "实时跟踪" : "静止初始化中..."
    }

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(spacing: 12) {
                    statusAndLanHeader
                    controlPanelCard
                    trajectoryCard
                    cameraPreviewCard
                    poseMetricsCard
                }
                .padding(.horizontal, 12)
                .padding(.vertical, 8)
            }
            .background(Color(red: 0.04, green: 0.06, blue: 0.10).ignoresSafeArea())
            .navigationTitle("OpenVINS Pro · 15 Pro")
            .navigationBarTitleDisplayMode(.inline)
        }
    }

    // MARK: - Top Status + LAN URL Bar
    private var statusAndLanHeader: some View {
        HStack(spacing: 8) {
            HStack(spacing: 6) {
                Circle()
                    .fill(statusColor)
                    .frame(width: 9, height: 9)
                Text(statusLabel)
                    .font(.caption.bold())
                    .foregroundColor(.white)
            }
            .padding(.horizontal, 10)
            .padding(.vertical, 6)
            .background(Color.white.opacity(0.08))
            .clipShape(Capsule())

            Spacer()

            Button {
                UIPasteboard.general.string = controller.lanURLText
                copiedBanner = true
                DispatchQueue.main.asyncAfter(deadline: .now() + 1.5) { copiedBanner = false }
            } label: {
                HStack(spacing: 5) {
                    Image(systemName: copiedBanner ? "checkmark.circle.fill" : "network")
                        .font(.caption2)
                        .foregroundColor(copiedBanner ? .green : Color(red: 0.22, green: 0.74, blue: 0.97))
                    Text(copiedBanner ? "已复制局域网网址" : controller.lanURLText)
                        .font(.caption2.monospaced())
                        .foregroundColor(.white.opacity(0.9))
                        .lineLimit(1)
                }
                .padding(.horizontal, 10)
                .padding(.vertical, 6)
                .background(Color.white.opacity(0.08))
                .clipShape(Capsule())
            }
        }
    }

    // MARK: - Controls (Lens / FPS / Start / Stop / Clear)
    private var controlPanelCard: some View {
        VStack(spacing: 10) {
            HStack(spacing: 10) {
                Picker("镜头", selection: $controller.selectedLens) {
                    ForEach(CameraLensOption.allCases) { lens in
                        Text(lens.displayName).tag(lens)
                    }
                }
                .pickerStyle(.menu)
                .disabled(controller.mode != .idle)
                .padding(.horizontal, 8)
                .padding(.vertical, 4)
                .background(Color.white.opacity(0.07))
                .cornerRadius(8)

                Spacer()

                Picker("FPS", selection: $controller.selectedFps) {
                    Text("15 Hz").tag(15)
                    Text("20 Hz").tag(20)
                    Text("30 Hz").tag(30)
                }
                .pickerStyle(.segmented)
                .frame(width: 156)
                .disabled(controller.mode != .idle)
            }

            HStack(spacing: 10) {
                Button {
                    controller.startLiveVIO()
                } label: {
                    Label("开始 VIO", systemImage: "play.fill")
                        .font(.subheadline.bold())
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 10)
                }
                .buttonStyle(.borderedProminent)
                .tint(Color(red: 0.08, green: 0.64, blue: 0.29))
                .disabled(controller.mode != .idle)

                Button {
                    controller.stopCurrentOperation()
                } label: {
                    Label("结束", systemImage: "stop.fill")
                        .font(.subheadline.bold())
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 10)
                }
                .buttonStyle(.borderedProminent)
                .tint(Color(red: 0.86, green: 0.15, blue: 0.15))
                .disabled(!isLive)

                Button {
                    controller.clearTrajectoryDisplay()
                } label: {
                    Image(systemName: "trash")
                        .font(.subheadline.bold())
                        .padding(.vertical, 10)
                        .padding(.horizontal, 12)
                }
                .buttonStyle(.bordered)
                .tint(.gray)
            }

            HStack {
                Toggle(isOn: $controller.recordEuroc) {
                    Text("同时录制 EuRoC 数据集（Documents/Logs）")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                .disabled(controller.mode != .idle)
                .tint(Color(red: 0.22, green: 0.74, blue: 0.97))
            }

            // Quick calibration readiness pills
            let lc = controller.profile.lensCalib(for: controller.selectedLens)
            HStack(spacing: 6) {
                calibDot("静态IMU", ok: controller.profile.calibratedStatic)
                calibDot("6面加计", ok: controller.profile.calibrated6Pos)
                calibDot("内参", ok: lc.calibratedIntrinsics)
                calibDot("外参/td", ok: lc.calibratedCamImu)
                Spacer()
                Text(String(format: "td %.1fms", controller.tdMs))
                    .font(.caption2.monospaced())
                    .foregroundColor(.cyan)
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    private func calibDot(_ label: String, ok: Bool) -> some View {
        HStack(spacing: 3) {
            Circle()
                .fill(ok ? Color.green : Color.orange.opacity(0.75))
                .frame(width: 6, height: 6)
            Text(label)
                .font(.caption2)
                .foregroundColor(ok ? .white.opacity(0.9) : .secondary)
        }
        .padding(.horizontal, 6)
        .padding(.vertical, 3)
        .background(Color.white.opacity(0.05))
        .cornerRadius(6)
    }

    // MARK: - 3D SceneKit Trajectory Card
    private var trajectoryCard: some View {
        VStack(spacing: 8) {
            HStack(spacing: 8) {
                Picker("视角", selection: $viewMode) {
                    ForEach(TrajectoryViewMode.allCases) { m in
                        Text(m.rawValue).tag(m)
                    }
                }
                .pickerStyle(.segmented)

                Button {
                    showSlamPoints.toggle()
                } label: {
                    Image(systemName: showSlamPoints ? "sparkles" : "sparkle")
                        .font(.caption)
                }
                .buttonStyle(.bordered)
                .tint(showSlamPoints ? .cyan : .gray)

                Button {
                    followPose.toggle()
                } label: {
                    Image(systemName: followPose ? "location.fill" : "location")
                        .font(.caption)
                }
                .buttonStyle(.bordered)
                .tint(followPose ? .cyan : .gray)

                Button {
                    resetCamToken += 1
                } label: {
                    Image(systemName: "arrow.counterclockwise")
                        .font(.caption)
                }
                .buttonStyle(.bordered)
                .tint(.gray)
            }

            ZStack(alignment: .bottomLeading) {
                TrajectorySceneView(
                    trajectory: controller.trajectory,
                    slamPoints: controller.slamPoints,
                    activePose: nil,
                    livePos: controller.pos,
                    liveQuat: controller.quat,
                    viewMode: viewMode,
                    showSlamPoints: showSlamPoints,
                    followPose: followPose,
                    resetToken: resetCamToken
                )
                .frame(height: 310)
                .clipShape(RoundedRectangle(cornerRadius: 10))

                HStack(spacing: 10) {
                    Text("点 \(controller.trajectory.count)")
                    Text(String(format: "里程 %.2fm", controller.totalDist))
                    Text("SLAM \(controller.slamCount)")
                }
                .font(.caption2.monospaced())
                .foregroundColor(.white.opacity(0.9))
                .padding(.horizontal, 8)
                .padding(.vertical, 4)
                .background(Color.black.opacity(0.55))
                .cornerRadius(6)
                .padding(8)
            }
        }
        .padding(10)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Live OpenVINS Camera Feature Tracking Preview
    private var cameraPreviewCard: some View {
        VStack(spacing: 8) {
            HStack {
                Label("实时特征跟踪画面 (KLT)", systemImage: "camera.viewfinder")
                    .font(.caption.bold())
                    .foregroundColor(.white.opacity(0.9))
                Spacer()
                Text(String(format: "%.1fHz · %.1fms · 曝光 %.1fms",
                            controller.vioHz, controller.procMs, controller.expMs))
                    .font(.caption2.monospaced())
                    .foregroundColor(.secondary)
                Button {
                    camRotDeg = Double((Int(camRotDeg) + 90) % 360)
                } label: {
                    Text("\(Int(camRotDeg))°")
                        .font(.caption2.monospaced())
                        .padding(.horizontal, 7)
                        .padding(.vertical, 3)
                        .background(Color.white.opacity(0.10))
                        .cornerRadius(6)
                }
            }

            ZStack {
                RoundedRectangle(cornerRadius: 10)
                    .fill(Color.black)
                    .frame(height: 220)

                if let img = controller.latestPreviewImage {
                    Image(uiImage: img)
                        .resizable()
                        .scaledToFit()
                        .rotationEffect(.degrees(camRotDeg))
                        .frame(maxHeight: 215)
                        .clipped()
                } else {
                    VStack(spacing: 6) {
                        Image(systemName: "video.slash")
                            .font(.title3)
                            .foregroundColor(.secondary)
                        Text(isLive ? "等待 OpenVINS 视觉帧..." : "点击「开始 VIO」启动实时追踪")
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                }
            }
            .clipShape(RoundedRectangle(cornerRadius: 10))
        }
        .padding(10)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - 6-DoF Pose & Health Metrics
    private var poseMetricsCard: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Label("6-DoF 位姿与状态", systemImage: "cube.transparent")
                    .font(.caption.bold())
                    .foregroundColor(.white.opacity(0.9))
                Spacer()
                Text(String(format: "运行 %.1fs · IMU %.0fHz · 丢帧 %llu",
                            controller.elapsedS, controller.imuHz, controller.dropCount))
                    .font(.caption2.monospaced())
                    .foregroundColor(.secondary)
            }

            LazyVGrid(columns: Array(repeating: GridItem(.flexible(), spacing: 8), count: 3), spacing: 8) {
                metricBox("X (m)", String(format: "%+.3f", controller.pos[0]), .red)
                metricBox("Y (m)", String(format: "%+.3f", controller.pos[1]), .green)
                metricBox("Z (m)", String(format: "%+.3f", controller.pos[2]), .blue)
                metricBox("Roll (°)", String(format: "%+.1f", controller.eulerDeg[0]), .orange)
                metricBox("Pitch (°)", String(format: "%+.1f", controller.eulerDeg[1]), .yellow)
                metricBox("Yaw (°)", String(format: "%+.1f", controller.eulerDeg[2]), .cyan)
                metricBox("速度 (m/s)", String(format: "%.2f", controller.speed), .white)
                metricBox("时偏 td", String(format: "%+.1fms", controller.tdMs), .mint)
                metricBox("陀螺偏 bg", String(format: "%.3f", hypot(controller.bg[0], hypot(controller.bg[1], controller.bg[2]))), .purple)
            }
        }
        .padding(10)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    private func metricBox(_ title: String, _ value: String, _ accent: Color) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(title)
                .font(.caption2)
                .foregroundColor(.secondary)
            Text(value)
                .font(.subheadline.bold().monospaced())
                .foregroundColor(accent)
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(8)
        .background(Color.white.opacity(0.05))
        .cornerRadius(8)
    }
}
