import SwiftUI

struct CalibrationWizardView: View {
    @EnvironmentObject var controller: VIOSessionController
    @State private var staticDurationSec: Int = 30
    @State private var syncDurationSec: Int = 16

    private var isCalibrating: Bool {
        controller.mode != .idle && controller.mode != .liveVIO
    }

    private var activeLensCalib: CalibrationProfile.LensCalibration {
        controller.profile.lensCalib(for: controller.selectedLens)
    }

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(spacing: 14) {
                    lensSelectorHeader

                    if isCalibrating || !controller.calibStatusText.isEmpty {
                        liveProgressBanner
                    }

                    stage1StaticImuCard
                    stage2SixPosCard
                    stage3CameraIntrinsicsCard
                    stage4CamImuSyncCard
                }
                .padding(.horizontal, 12)
                .padding(.vertical, 8)
            }
            .background(Color(red: 0.04, green: 0.06, blue: 0.10).ignoresSafeArea())
            .navigationTitle("四步离线标定向导")
            .navigationBarTitleDisplayMode(.inline)
        }
    }

    // MARK: - Active Lens Header
    private var lensSelectorHeader: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text("当前标定镜头")
                    .font(.subheadline.bold())
                Spacer()
                Picker("镜头", selection: $controller.selectedLens) {
                    ForEach(CameraLensOption.allCases) { lens in
                        Text(lens.displayName).tag(lens)
                    }
                }
                .pickerStyle(.menu)
                .disabled(controller.mode != .idle)
            }
            Text("建议按 1 → 2 → 3 → 4 顺序完成。IMU 标定（1、2）为双镜头共享；相机内参与外参/时偏（3、4）按 0.5× / 1× 分别独立保存，并自动生成 OpenVINS 所需 YAML。")
                .font(.caption)
                .foregroundColor(.secondary)
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Live Progress Banner
    private var liveProgressBanner: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Image(systemName: isCalibrating ? "waveform.path.ecg" : "checkmark.seal.fill")
                    .foregroundColor(isCalibrating ? .cyan : .green)
                Text(controller.calibStatusText)
                    .font(.caption)
                    .foregroundColor(.white)
                Spacer()
                if isCalibrating {
                    Button("中止") {
                        controller.stopCurrentOperation()
                    }
                    .font(.caption.bold())
                    .buttonStyle(.borderedProminent)
                    .tint(.red)
                }
            }
            ProgressView(value: controller.calibProgress)
                .tint(.cyan)
        }
        .padding(12)
        .background(Color(red: 0.09, green: 0.15, blue: 0.25))
        .cornerRadius(12)
        .overlay(RoundedRectangle(cornerRadius: 12).stroke(Color.cyan.opacity(0.35)))
    }

    // MARK: - Stage 1: Static IMU Bias & Allan Variance
    private var stage1StaticImuCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            stageHeader(
                step: "1",
                title: "静态 IMU 陀螺零偏 + Allan 噪声",
                done: controller.profile.calibratedStatic
            )

            Text("将 iPhone 15 Pro 平放在稳固桌面保持完全静止。实时计算陀螺零偏、白噪声密度与随机游走，并自动乘 5× 膨胀写入 OpenVINS IMU 模型。")
                .font(.caption)
                .foregroundColor(.secondary)

            HStack(spacing: 10) {
                Picker("时长", selection: $staticDurationSec) {
                    Text("30 秒 (快速)").tag(30)
                    Text("60 秒 (推荐)").tag(60)
                    Text("300 秒 (精细)").tag(300)
                }
                .pickerStyle(.segmented)
                .disabled(controller.mode != .idle)

                Button {
                    controller.startStaticImuCalibration(durationSeconds: staticDurationSec)
                } label: {
                    Text(controller.mode == .calibStatic ? "采集中..." : "开始")
                        .font(.caption.bold())
                        .padding(.horizontal, 12)
                        .padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .tint(.cyan)
                .disabled(controller.mode != .idle)
            }

            if controller.profile.calibratedStatic {
                let p = controller.profile
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "bg = [%+.5f, %+.5f, %+.5f] rad/s · %.0fHz",
                                p.gyroBias[0], p.gyroBias[1], p.gyroBias[2], p.imuRateHz))
                    Text(String(format: "OV gyro_n=%.2e  gyro_rw=%.2e", p.gyroNoiseOv, p.gyroRwOv))
                    Text(String(format: "OV acc_n =%.2e  acc_rw =%.2e", p.accelNoiseOv, p.accelRwOv))
                    if let r = controller.staticResult, r.motionWarnings > 0 {
                        Text("⚠️ 检测到 \(r.motionWarnings) 处微震，建议重新静止采集")
                            .foregroundColor(.orange)
                    }
                }
                .font(.caption2.monospaced())
                .foregroundColor(.white.opacity(0.85))
                .padding(8)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(Color.black.opacity(0.28))
                .cornerRadius(8)
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Stage 2: 6-Position Accel Calibration
    private var stage2SixPosCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            stageHeader(
                step: "2",
                title: "6 面手工加速度计标定",
                done: controller.profile.calibrated6Pos
            )

            Text("将手机依次贴稳桌面/直角支撑面放置于 +Z(屏朝上)、-Z(屏朝下)、+Y(底边立)、-Y(顶边立)、+X(左边立)、-X(右边立) 6 个方向，每面静止 3 秒自动锁存。")
                .font(.caption)
                .foregroundColor(.secondary)

            HStack {
                Button {
                    controller.startSixPosCalibration()
                } label: {
                    Label(controller.mode == .calib6Pos ? "6面采集中..." : "开始 6 面标定", systemImage: "cube")
                        .font(.caption.bold())
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .tint(.indigo)
                .disabled(controller.mode != .idle)
            }

            // 6 face chips
            let faces = ["+Z", "-Z", "+Y", "-Y", "+X", "-X"]
            LazyVGrid(columns: Array(repeating: GridItem(.flexible(), spacing: 6), count: 6), spacing: 6) {
                ForEach(faces, id: \.self) { f in
                    let done = controller.sixPosCapturedFaces[f] != nil
                    let isCur = controller.mode == .calib6Pos && controller.sixPosLiveFace == f
                    Text(f)
                        .font(.caption.bold().monospaced())
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 6)
                        .background(done ? Color.green.opacity(0.75) : (isCur ? Color.cyan.opacity(0.45) : Color.white.opacity(0.07)))
                        .foregroundColor(.white)
                        .cornerRadius(7)
                }
            }

            if controller.mode == .calib6Pos {
                let a = controller.sixPosLiveAcc
                Text(String(format: "实时比力 f = [%+.2f, %+.2f, %+.2f] m/s²  当前朝向: %@",
                            a[0], a[1], a[2], controller.sixPosLiveFace))
                    .font(.caption2.monospaced())
                    .foregroundColor(.cyan)
            }

            if controller.profile.calibrated6Pos {
                let p = controller.profile
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "ba = [%+.5f, %+.5f, %+.5f] m/s²", p.accelBias[0], p.accelBias[1], p.accelBias[2]))
                    Text(String(format: "sa = [%.5f, %.5f, %.5f]", p.accelScale[0], p.accelScale[1], p.accelScale[2]))
                    if let r = controller.sixPosResult, r.rawNorms.count == 6, r.calNorms.count == 6 {
                        let rawMaxErr = r.rawNorms.map { abs($0.doubleValue - 9.80665) }.max() ?? 0
                        let calMaxErr = r.calNorms.map { abs($0.doubleValue - 9.80665) }.max() ?? 0
                        Text(String(format: "重力模长最大误差：%.4f → %.5f m/s²", rawMaxErr, calMaxErr))
                            .foregroundColor(.green)
                    }
                }
                .font(.caption2.monospaced())
                .foregroundColor(.white.opacity(0.85))
                .padding(8)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(Color.black.opacity(0.28))
                .cornerRadius(8)
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Stage 3: Checkerboard Camera Intrinsics
    private var stage3CameraIntrinsicsCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            stageHeader(
                step: "3",
                title: "相机内参与畸变标定（\(controller.selectedLens.shortLabel)）",
                done: activeLensCalib.calibratedIntrinsics
            )

            let isUW = (controller.selectedLens == .ultraWide)
            Text("对准电脑/平板屏幕的棋盘格（\(isUW ? "0.5× 自动采用 equidistant 广角鱼眼模型" : "1× 采用 radtan 针孔模型")），移动到中心与四个角落并**每处稍停稳半秒**自动抓拍 \(controller.cbTargetViews) 帧清晰画面。")
                .font(.caption)
                .foregroundColor(.secondary)

            HStack(spacing: 8) {
                stepperMini("内角列", value: $controller.cbCols, range: 4...14)
                stepperMini("内角行", value: $controller.cbRows, range: 3...12)
                VStack(alignment: .leading, spacing: 2) {
                    Text("格宽(mm)").font(.caption2).foregroundColor(.secondary)
                    TextField("25", value: $controller.cbSquareMm, format: .number)
                        .keyboardType(.decimalPad)
                        .font(.caption.monospaced())
                        .padding(5)
                        .background(Color.white.opacity(0.08))
                        .cornerRadius(6)
                }
                .frame(width: 72)
            }
            .disabled(controller.mode != .idle)

            HStack(spacing: 8) {
                Button {
                    controller.startCheckerboardCalibration()
                } label: {
                    Label(controller.mode == .calibCheckerboard ? "抓拍 \(controller.cbCapturedCount)/\(controller.cbTargetViews)" : "棋盘格自动标定",
                          systemImage: "checkerboard.rectangle")
                        .font(.caption.bold())
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .tint(.teal)
                .disabled(controller.mode != .idle)

                Button {
                    controller.applyAppleFactoryIntrinsics()
                } label: {
                    Text("用 Apple 出厂内参")
                        .font(.caption.bold())
                        .padding(.vertical, 6)
                }
                .buttonStyle(.bordered)
                .tint(.cyan)
                .disabled(controller.mode != .idle || controller.liveFactoryIntrinsics == nil)
            }

            if controller.mode == .calibCheckerboard, let preview = controller.calibPreviewImage {
                Image(uiImage: preview)
                    .resizable()
                    .scaledToFit()
                    .frame(maxHeight: 200)
                    .frame(maxWidth: .infinity)
                    .cornerRadius(8)
            }

            if activeLensCalib.calibratedIntrinsics {
                let lc = activeLensCalib
                let dm = lc.resolvedDistortionModel(for: controller.selectedLens)
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "fx=%.2f fy=%.2f cx=%.2f cy=%.2f (%dx%d)",
                                lc.fx, lc.fy, lc.cx, lc.cy, lc.width, lc.height))
                    Text(String(format: "%@=[%+.4f, %+.4f, %+.4f, %+.4f]  RMSE=%.3fpx",
                                dm, lc.k1, lc.k2, lc.p1, lc.p2, lc.rmsePx))
                }
                .font(.caption2.monospaced())
                .foregroundColor(.white.opacity(0.85))
                .padding(8)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(Color.black.opacity(0.28))
                .cornerRadius(8)
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Stage 4: Handheld Cam-IMU Extrinsics & Time Offset
    private var stage4CamImuSyncCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            stageHeader(
                step: "4",
                title: "相机–IMU 外参 T_imu_cam & 时偏 td",
                done: activeLensCalib.calibratedCamImu
            )

            Text("对准 1–2 米外纹理丰富场景，原地平稳做 Pitch / Yaw / Roll 三轴旋转（尽量少平移）。通过 KLT 光流旋转角速度与陀螺仪互相关，同时解算软件时偏 td 与旋转外参。")
                .font(.caption)
                .foregroundColor(.secondary)

            HStack(spacing: 10) {
                Picker("采集时长", selection: $syncDurationSec) {
                    Text("12 秒").tag(12)
                    Text("16 秒 (推荐)").tag(16)
                    Text("24 秒").tag(24)
                }
                .pickerStyle(.segmented)
                .disabled(controller.mode != .idle)

                Button {
                    controller.startCamImuSyncCalibration(durationSeconds: syncDurationSec)
                } label: {
                    Text(controller.mode == .calibCamImu ? "采集中..." : "开始")
                        .font(.caption.bold())
                        .padding(.horizontal, 12)
                        .padding(.vertical, 6)
                }
                .buttonStyle(.borderedProminent)
                .tint(.orange)
                .disabled(controller.mode != .idle)
            }

            if controller.mode == .calibCamImu {
                Text("已采集：相机 \(controller.syncFrameCount) 帧 · IMU \(controller.syncImuCount) 帧")
                    .font(.caption2.monospaced())
                    .foregroundColor(.orange)
            }

            if activeLensCalib.calibratedCamImu {
                let lc = activeLensCalib
                let r = lc.rIcRowMajor
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "timeshift_cam_imu = %+.2f ms   相关系数 r = %.3f",
                                lc.timeshiftCamImuS * 1e3, lc.syncCorrR))
                        .foregroundColor(lc.syncCorrR >= 0.85 ? .green : .orange)
                    if r.count == 9 {
                        Text("T_imu_cam (R_IC):")
                            .foregroundColor(.secondary)
                        Text(String(format: "[%+.4f, %+.4f, %+.4f]", r[0], r[1], r[2]))
                        Text(String(format: "[%+.4f, %+.4f, %+.4f]", r[3], r[4], r[5]))
                        Text(String(format: "[%+.4f, %+.4f, %+.4f]", r[6], r[7], r[8]))
                    }
                    if let res = controller.syncResult, res.ok, res.axisCorrelations.count == 3 {
                        Text(String(format: "三轴相关 [%.3f, %.3f, %.3f] · RMSE %.3f rad/s · 倾角 %.2f°",
                                    res.axisCorrelations[0].doubleValue,
                                    res.axisCorrelations[1].doubleValue,
                                    res.axisCorrelations[2].doubleValue,
                                    res.omegaRmseRads,
                                    res.angleFromOrthoDeg))
                            .foregroundColor(.cyan)
                    }
                }
                .font(.caption2.monospaced())
                .foregroundColor(.white.opacity(0.85))
                .padding(8)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(Color.black.opacity(0.28))
                .cornerRadius(8)
            }
        }
        .padding(12)
        .background(Color(red: 0.07, green: 0.10, blue: 0.16))
        .cornerRadius(14)
        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color.white.opacity(0.08)))
    }

    // MARK: - Helpers
    private func stageHeader(step: String, title: String, done: Bool) -> some View {
        HStack(spacing: 8) {
            Text(step)
                .font(.caption.bold())
                .frame(width: 22, height: 22)
                .background(done ? Color.green : Color.cyan)
                .foregroundColor(.black)
                .clipShape(Circle())
            Text(title)
                .font(.subheadline.bold())
                .foregroundColor(.white)
            Spacer()
            Image(systemName: done ? "checkmark.circle.fill" : "circle.dashed")
                .foregroundColor(done ? .green : .secondary)
        }
    }

    private func stepperMini(_ label: String, value: Binding<Int>, range: ClosedRange<Int>) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            Text("\(label): \(value.wrappedValue)")
                .font(.caption2)
                .foregroundColor(.secondary)
            Stepper("", value: value, in: range)
                .labelsHidden()
        }
    }
}
