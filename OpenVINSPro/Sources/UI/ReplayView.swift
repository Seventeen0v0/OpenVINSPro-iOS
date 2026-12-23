import SwiftUI

struct ReplayView: View {
    @EnvironmentObject var controller: VIOSessionController

    @State private var selectedTraj: SavedTrajInfo? = nil
    @State private var loadedPoses: [TrajPose] = []
    @State private var playIndex: Double = 0
    @State private var isPlaying: Bool = false
    @State private var speedMul: Double = 1.0
    @State private var viewMode: TrajectoryViewMode = .free3D
    @State private var resetCamToken: Int = 0
    @State private var replayTimer: Timer? = nil

    private var currentPose: TrajPose? {
        guard !loadedPoses.isEmpty else { return nil }
        let idx = max(0, min(loadedPoses.count - 1, Int(playIndex)))
        return loadedPoses[idx]
    }

    private var displayedPrefix: [TrajPose] {
        guard !loadedPoses.isEmpty else { return [] }
        let idx = max(0, min(loadedPoses.count - 1, Int(playIndex)))
        return Array(loadedPoses[0...idx])
    }

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(spacing: 12) {
                    if !loadedPoses.isEmpty {
                        replayViewerCard
                        playbackControlsCard
                    }
                    savedListCard
                }
                .padding(.horizontal, 12)
                .padding(.vertical, 8)
            }
            .background(Color(red: 0.04, green: 0.06, blue: 0.10).ignoresSafeArea())
            .navigationTitle("历史轨迹回放与导出")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .topBarTrailing) {
                    Button {
                        controller.refreshSavedTrajs()
                    } label: {
                        Image(systemName: "arrow.clockwise")
                    }
                }
            }
            .onAppear {
                controller.refreshSavedTrajs()
                if selectedTraj == nil, let first = controller.savedTrajs.first {
                    selectTrajectory(first)
                }
            }
            .onDisappear {
                stopPlayback()
            }
        }
    }

    // MARK: - 3D SceneKit Replay Viewer
    private var replayViewerCard: some View {
        VStack(spacing: 8) {
            HStack {
                Picker("视角", selection: $viewMode) {
                    ForEach(TrajectoryViewMode.allCases) { m in
                        Text(m.rawValue).tag(m)
                    }
                }
                .pickerStyle(.segmented)

                Button {
                    resetCamToken += 1
                } label: {
                    Image(systemName: "arrow.counterclockwise")
                        .font(.caption)
                }
                .buttonStyle(.bordered)
                .tint(.gray)
            }

            TrajectorySceneView(
                trajectory: displayedPrefix,
                slamPoints: [],
                activePose: currentPose,
                livePos: nil,
                liveQuat: nil,
                viewMode: viewMode,
                showSlamPoints: false,
                followPose: false,
                resetToken: resetCamToken
            )
            .frame(height: 300)
            .clipShape(RoundedRectangle(cornerRadius: 10))

            if let p = currentPose {
                let e = VIOSessionController.quatToEulerDeg(qx: p.qx, qy: p.qy, qz: p.qz, qw: p.qw)
                HStack {
                    Text(String(format: "t=%.2fs  Pos=[%+.2f, %+.2f, %+.2f]m", p.tRel, p.x, p.y, p.z))
                    Spacer()
                    Text(String(format: "R/P/Y=[%.0f°,%.0f°,%.0f°]  v=%.2fm/s", e[0], e[1], e[2], p.speed))
                }
                .font(.caption2.monospaced())
                .foregroundColor(.cyan)
            }
        }
        .padding(10)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Playback Controls
    private var playbackControlsCard: some View {
        VStack(spacing: 10) {
            Slider(value: $playIndex, in: 0...Double(max(1, loadedPoses.count - 1)), step: 1)
                .tint(.cyan)

            HStack(spacing: 10) {
                Button {
                    if isPlaying { stopPlayback() } else { startPlayback() }
                } label: {
                    Label(isPlaying ? "暂停" : "播放", systemImage: isPlaying ? "pause.fill" : "play.fill")
                        .font(.caption.bold())
                        .padding(.horizontal, 12)
                        .padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .tint(.cyan)

                Picker("倍速", selection: $speedMul) {
                    Text("0.5×").tag(0.5)
                    Text("1×").tag(1.0)
                    Text("2×").tag(2.0)
                }
                .pickerStyle(.segmented)
                .frame(width: 145)

                Spacer()

                if let cur = selectedTraj {
                    ShareLink(item: cur.url) {
                        Label("导出 TUM", systemImage: "square.and.arrow.up")
                            .font(.caption.bold())
                    }
                    .buttonStyle(.bordered)
                    .tint(.green)
                }
            }
        }
        .padding(10)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Saved Trajectory List
    private var savedListCard: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Label("已保存轨迹（TUM 格式）", systemImage: "list.bullet.rectangle")
                    .font(.subheadline.bold())
                Spacer()
                Text("共 \(controller.savedTrajs.count) 条")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }

            Text("注：所有 TUM 轨迹与勾选录制的 EuRoC 数据集（rec_*/mav0）均保存在「文件」App → 我的 iPhone → OpenVINSPro → Logs，可直接隔空投送或连接电脑导出。")
                .font(.caption2)
                .foregroundColor(.secondary)

            if controller.savedTrajs.isEmpty {
                Text("暂无历史轨迹，请先在「实时 VIO」标签页运行一次。")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .padding(.vertical, 16)
                    .frame(maxWidth: .infinity)
            } else {
                ForEach(controller.savedTrajs) { item in
                    let isSel = selectedTraj?.id == item.id
                    HStack {
                        Button {
                            selectTrajectory(item)
                        } label: {
                            HStack {
                                VStack(alignment: .leading, spacing: 2) {
                                    Text(item.name)
                                        .font(.caption.bold().monospaced())
                                        .foregroundColor(.white)
                                    Text("\(item.mtimeText) · \(item.poseCount) 帧位姿")
                                        .font(.caption2)
                                        .foregroundColor(.secondary)
                                }
                                Spacer()
                                if isSel {
                                    Image(systemName: "checkmark.circle.fill")
                                        .foregroundColor(.cyan)
                                }
                            }
                            .contentShape(Rectangle())
                        }
                        .buttonStyle(.plain)

                        ShareLink(item: item.url) {
                            Image(systemName: "square.and.arrow.up")
                                .font(.caption)
                                .foregroundColor(.cyan)
                                .padding(6)
                        }
                    }
                    .padding(10)
                    .background(isSel ? Color.cyan.opacity(0.14) : Color.white.opacity(0.05))
                    .cornerRadius(10)
                }
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Playback Timer
    private func selectTrajectory(_ item: SavedTrajInfo) {
        stopPlayback()
        selectedTraj = item
        loadedPoses = controller.loadTumTrajectory(name: item.name)
        playIndex = Double(max(0, loadedPoses.count - 1))
        resetCamToken += 1
    }

    private func startPlayback() {
        guard loadedPoses.count > 1 else { return }
        if Int(playIndex) >= loadedPoses.count - 1 {
            playIndex = 0
        }
        isPlaying = true
        replayTimer?.invalidate()
        replayTimer = Timer.scheduledTimer(withTimeInterval: 0.05, repeats: true) { _ in
            let step = max(1.0, speedMul * 1.5)
            let next = playIndex + step
            if next >= Double(loadedPoses.count - 1) {
                playIndex = Double(loadedPoses.count - 1)
                stopPlayback()
            } else {
                playIndex = next
            }
        }
    }

    private func stopPlayback() {
        isPlaying = false
        replayTimer?.invalidate()
        replayTimer = nil
    }
}
