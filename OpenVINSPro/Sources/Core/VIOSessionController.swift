import Combine
import Foundation
import UIKit

struct TrajPose: Identifiable {
    let id: Int
    let tRel: Double
    let timestamp: Double
    let x: Double
    let y: Double
    let z: Double
    let qx: Double
    let qy: Double
    let qz: Double
    let qw: Double
    let speed: Double
}

struct SavedTrajInfo: Identifiable {
    var id: String { name }
    let name: String
    let url: URL
    let poseCount: Int
    let mtimeText: String
}

enum AppOperationMode: Equatable {
    case idle
    case liveVIO
    case calibStatic
    case calib6Pos
    case calibCheckerboard
    case calibCamImu
}

@MainActor
final class VIOSessionController: ObservableObject {
    // MARK: - Published VIO State
    @Published var mode: AppOperationMode = .idle
    @Published var selectedLens: CameraLensOption = .ultraWide
    @Published var selectedFps: Int = 20
    @Published var recordEuroc: Bool = false
    @Published var profile: CalibrationProfile = CalibrationStore.shared.profile

    @Published var isInitialized: Bool = false
    @Published var elapsedS: Double = 0.0
    @Published var pos: [Double] = [0, 0, 0]
    @Published var quat: [Double] = [0, 0, 0, 1] // Hamilton R_ItoG [qx,qy,qz,qw]
    @Published var eulerDeg: [Double] = [0, 0, 0] // Roll, Pitch, Yaw
    @Published var speed: Double = 0.0
    @Published var totalDist: Double = 0.0
    @Published var tdMs: Double = 8.0
    @Published var slamCount: Int = 0
    @Published var vioHz: Double = 0.0
    @Published var procMs: Double = 0.0
    @Published var imuHz: Double = 0.0
    @Published var expMs: Double = 0.0
    @Published var camRx: UInt64 = 0
    @Published var dropCount: UInt64 = 0
    @Published var bg: [Double] = [0, 0, 0]
    @Published var slamPoints: [[Double]] = []
    @Published var trajectory: [TrajPose] = []
    @Published var latestPreviewImage: UIImage? = nil
    @Published var lastError: String? = nil
    @Published var currentTrajFileName: String? = nil
    @Published var savedTrajs: [SavedTrajInfo] = []
    @Published var lanURLText: String = "未连接 Wi-Fi"

    // MARK: - Published Calibration State
    @Published var calibProgress: Double = 0.0
    @Published var calibStatusText: String = ""
    @Published var calibPreviewImage: UIImage? = nil
    @Published var liveFactoryIntrinsics: [Double]? = nil

    // Stage 1 (Static IMU)
    @Published var staticResult: OVStaticImuResultObj? = nil

    // Stage 2 (6-Pos Accel)
    @Published var sixPosLiveAcc: [Double] = [0, 0, 0]
    @Published var sixPosLiveFace: String = "--"
    @Published var sixPosCapturedFaces: [String: [Double]] = [:]
    @Published var sixPosResult: OVSixPosImuResultObj? = nil

    // Stage 3 (Checkerboard)
    @Published var cbCols: Int = 8
    @Published var cbRows: Int = 6
    @Published var cbSquareMm: Double = 25.0
    @Published var cbTargetViews: Int = 20
    @Published var cbCapturedCount: Int = 0
    @Published var cbResult: OVCamIntrinsicsResultObj? = nil

    // Stage 4 (Cam-IMU Sync & R_CI)
    @Published var syncFrameCount: Int = 0
    @Published var syncImuCount: Int = 0
    @Published var syncResult: OVCamImuSyncResultObj? = nil

    // MARK: - Internal Engine & Sensors
    private let bridge = OVBridge()
    private let sensors = SensorManager()
    private var pollTimer: Timer?
    private var fetchedTrajCount: UInt = 0
    private var lastVizSeq: UInt64 = 0
    private var webServer: LANWebServer?

    // Calibration temporary buffers (accessed on sensor/background queues protected by calibLock)
    private let calibLock = NSLock()
    private var staticFlatBuf: [NSNumber] = []
    private var staticTargetCount: Int = 3000
    private var staticFinished = false

    private var sixPosAccWin: [[Double]] = []
    private var sixPosGyrWin: [[Double]] = []
    private var sixPosHoldAcc: [[Double]] = []
    private var sixPosHoldGyr: [[Double]] = []
    private var sixPosHoldingFace: String? = nil
    private var sixPosAccMeans: [String: [Double]] = [:]
    private var sixPosGyrMeans: [String: [Double]] = [:]

    private var cbViews: [[NSNumber]] = []
    private var cbLastCaptureTime: Double = 0.0
    private var cbLastCenter: (Float, Float)? = nil
    private var cbPrevFrameCenter: (Float, Float)? = nil
    private var cbImgWidth: Int = 640
    private var cbImgHeight: Int = 480
    private var cbBusy: Bool = false

    private var syncStopTimer: Timer?

    // Thread-safe mirrors for LANWebServer (explicitly synchronized by webMirrorLock)
    private let webMirrorLock = NSLock()
    private nonisolated(unsafe) var mirrorSnapshotDict: [String: Any] = [:]
    private nonisolated(unsafe) var mirrorTrajRows: [[Double]] = []
    private nonisolated(unsafe) var mirrorJpeg: Data? = nil
    private nonisolated(unsafe) var mirrorJpegSeq: UInt64 = 0

    init() {
        refreshSavedTrajs()
        startWebServer()
    }

    private func startWebServer() {
        let srv = LANWebServer(port: 8088, controller: self)
        srv.start()
        webServer = srv
        if let ip = LANWebServer.wifiIPAddress() {
            lanURLText = "http://\(ip):8088"
        } else {
            lanURLText = "端口 8088 (请连接 Wi-Fi)"
        }
    }

    // MARK: - Live OpenVINS Start / Stop
    func startLiveVIO(fpsOverride: Int? = nil, recordOverride: Bool? = nil) {
        guard mode == .idle else { return }
        if let f = fpsOverride { selectedFps = max(10, min(30, f)) }
        if let r = recordOverride { recordEuroc = r }
        lastError = nil

        SensorManager.requestCameraPermission { [weak self] granted in
            guard let self = self else { return }
            guard granted else {
                self.lastError = "未获得相机权限，请在系统设置中开启。"
                return
            }
            self.beginLiveVIOSession()
        }
    }

    private func beginLiveVIOSession() {
        let store = CalibrationStore.shared
        store.writeOpenVINSYamlFiles(for: selectedLens, fps: selectedFps)
        profile = store.profile

        let df = DateFormatter()
        df.locale = Locale(identifier: "en_US_POSIX")
        df.dateFormat = "yyyyMMdd_HHmmss"
        let tag = df.string(from: Date())
        let trajName = "traj_\(tag).txt"
        let trajPath = store.logsDir.appendingPathComponent(trajName).path
        let recDir = recordEuroc ? store.logsDir.appendingPathComponent("rec_\(tag)").path : ""

        let ok = bridge.start(withEstimatorConfig: store.estimatorConfigPath,
                              imuCalib: store.imuCalibPath,
                              trajOutput: trajPath,
                              eurocRecordDir: recDir,
                              jpegQuality: 75,
                              maxVizHz: 15.0)
        guard ok else {
            lastError = "OpenVINS 启动失败: \(bridge.lastError())"
            return
        }

        currentTrajFileName = trajName
        trajectory.removeAll()
        slamPoints.removeAll()
        totalDist = 0.0
        isInitialized = false
        fetchedTrajCount = 0
        lastVizSeq = 0
        mode = .liveVIO

        webMirrorLock.lock()
        mirrorTrajRows.removeAll()
        mirrorJpeg = nil
        mirrorJpegSeq = 0
        webMirrorLock.unlock()

        sensors.onImuSample = { [weak self] ts, ax, ay, az, gx, gy, gz in
            self?.bridge.feedImu(withTimestamp: ts, ax: ax, ay: ay, az: az, gx: gx, gy: gy, gz: gz)
        }
        sensors.onCameraFrame = { [weak self] pb, ts, expMs, factoryIntr in
            guard let self = self else { return }
            self.bridge.feedCameraPixelBuffer(pb, timestamp: ts, exposureMs: expMs)
            if let intr = factoryIntr {
                Task { @MainActor in self.liveFactoryIntrinsics = intr }
            }
        }

        sensors.startImu(rateHz: 100.0)
        sensors.startCamera(lens: selectedLens, fps: selectedFps) { [weak self] camOk, err in
            guard let self = self else { return }
            if !camOk {
                self.lastError = err ?? "相机启动失败"
                self.stopCurrentOperation()
            }
        }

        pollTimer?.invalidate()
        pollTimer = Timer.scheduledTimer(withTimeInterval: 0.066, repeats: true) { [weak self] _ in
            Task { @MainActor in self?.pollLiveVIO() }
        }
    }

    func stopCurrentOperation() {
        pollTimer?.invalidate()
        pollTimer = nil
        syncStopTimer?.invalidate()
        syncStopTimer = nil

        sensors.onImuSample = nil
        sensors.onCameraFrame = nil
        sensors.stopCamera()
        sensors.stopImu()

        if bridge.isRunning() {
            bridge.stop()
        }

        let prevMode = mode
        mode = .idle
        if prevMode == .liveVIO {
            updateWebMirror(running: false)
            refreshSavedTrajs()
        }
    }

    func clearTrajectoryDisplay() {
        trajectory.removeAll()
        slamPoints.removeAll()
        totalDist = 0.0
        webMirrorLock.lock()
        mirrorTrajRows.removeAll()
        webMirrorLock.unlock()
    }

    private func pollLiveVIO() {
        guard mode == .liveVIO else { return }
        let snap = bridge.getSnapshot()

        isInitialized = snap.initialized
        elapsedS = snap.elapsed
        pos = [snap.posX, snap.posY, snap.posZ]
        quat = [snap.qx, snap.qy, snap.qz, snap.qw]
        eulerDeg = Self.quatToEulerDeg(qx: snap.qx, qy: snap.qy, qz: snap.qz, qw: snap.qw)
        speed = snap.speed
        tdMs = snap.tdMs
        slamCount = snap.slamCount
        vioHz = snap.vioHz
        procMs = snap.procMs
        imuHz = snap.imuHz
        expMs = snap.expMs
        camRx = snap.camRx
        dropCount = snap.dropCount
        bg = [snap.bgX, snap.bgY, snap.bgZ]
        slamPoints = snap.slamPoints.map { arr in arr.map { $0.doubleValue } }

        var total: UInt = 0
        let newObjs = bridge.getTrajectory(since: fetchedTrajCount, outTotal: &total)
        if !newObjs.isEmpty {
            var newRows: [[Double]] = []
            newRows.reserveCapacity(newObjs.count)
            for o in newObjs {
                let idx = trajectory.count
                if let prev = trajectory.last {
                    let dx = o.x - prev.x, dy = o.y - prev.y, dz = o.z - prev.z
                    totalDist += sqrt(dx * dx + dy * dy + dz * dz)
                }
                let p = TrajPose(id: idx, tRel: o.tRel, timestamp: o.timestamp,
                                 x: o.x, y: o.y, z: o.z,
                                 qx: o.qx, qy: o.qy, qz: o.qz, qw: o.qw, speed: o.speed)
                trajectory.append(p)
                newRows.append([o.tRel, o.x, o.y, o.z, o.qx, o.qy, o.qz, o.qw, o.speed])
            }
            fetchedTrajCount = total
            webMirrorLock.lock()
            mirrorTrajRows.append(contentsOf: newRows)
            webMirrorLock.unlock()
        }

        var seq: UInt64 = 0
        if let jpg = bridge.getLatestVizJpeg(withOutSeq: &seq), seq != lastVizSeq {
            lastVizSeq = seq
            if let uiImg = UIImage(data: jpg) {
                latestPreviewImage = uiImg
            }
            webMirrorLock.lock()
            mirrorJpeg = jpg
            mirrorJpegSeq = seq
            webMirrorLock.unlock()
        }

        updateWebMirror(running: snap.running)
    }

    private func updateWebMirror(running: Bool) {
        let st: [String: Any] = [
            "running": running,
            "initialized": isInitialized,
            "elapsed": elapsedS,
            "pos": pos,
            "quat": quat,
            "vel": [0.0, 0.0, 0.0],
            "speed": speed,
            "td_ms": tdMs,
            "slam": slamCount,
            "vio_hz": vioHz,
            "proc_ms": procMs,
            "imu_hz": imuHz,
            "exp_ms": expMs,
            "cam_rx": camRx,
            "drop": dropCount,
            "pose_count": trajectory.count,
            "bg": bg,
            "ba": [0.0, 0.0, 0.0],
            "slam_pts": slamPoints
        ]
        webMirrorLock.lock()
        mirrorSnapshotDict = st
        webMirrorLock.unlock()
    }

    // MARK: - Stage 1: Static IMU Calibration (Gyro Bias + Allan Noise)
    func startStaticImuCalibration(durationSeconds: Int = 30) {
        stopCurrentOperation()
        mode = .calibStatic
        staticResult = nil
        calibProgress = 0.0
        calibStatusText = "请将 iPhone 平放于稳固桌面保持完全静止（\(durationSeconds) 秒）..."

        calibLock.lock()
        staticFlatBuf.removeAll(keepingCapacity: true)
        staticTargetCount = max(500, durationSeconds * 100)
        staticFinished = false
        calibLock.unlock()

        sensors.onImuSample = { [weak self] ts, ax, ay, az, gx, gy, gz in
            guard let self = self else { return }
            self.calibLock.lock()
            if self.staticFinished {
                self.calibLock.unlock()
                return
            }
            self.staticFlatBuf.append(contentsOf: [
                NSNumber(value: ts), NSNumber(value: ax), NSNumber(value: ay), NSNumber(value: az),
                NSNumber(value: gx), NSNumber(value: gy), NSNumber(value: gz)
            ])
            let count = self.staticFlatBuf.count / 7
            let target = self.staticTargetCount
            let done = count >= target
            var flatCopy: [NSNumber]? = nil
            if done {
                self.staticFinished = true
                flatCopy = self.staticFlatBuf
            }
            self.calibLock.unlock()

            if count % 25 == 0 || done {
                let prog = min(1.0, Double(count) / Double(target))
                Task { @MainActor in
                    self.calibProgress = prog
                    self.calibStatusText = done ? "正在计算 Allan 方差与陀螺静偏..." : "静止采集中：\(count) / \(target) 帧..."
                }
            }

            if let flat = flatCopy {
                DispatchQueue.global(qos: .userInitiated).async {
                    let res = OVBridge.calibrateImuStatic(fromFlatArray: flat, inflateFactor: 5.0)
                    Task { @MainActor in
                        self.stopCurrentOperation()
                        self.staticResult = res
                        self.calibProgress = 1.0
                        self.calibStatusText = res.message
                        if res.ok {
                            var p = CalibrationStore.shared.profile
                            p.calibratedStatic = true
                            p.imuRateHz = round(res.effRateHz)
                            p.gyroBias = res.gyroBias.map { $0.doubleValue }
                            p.gyroNoiseOv = res.gyroNoiseOv
                            p.gyroRwOv = res.gyroRwOv
                            p.accelNoiseOv = res.accelNoiseOv
                            p.accelRwOv = res.accelRwOv
                            CalibrationStore.shared.save(p, activeLens: self.selectedLens, fps: self.selectedFps)
                            self.profile = p
                        }
                    }
                }
            }
        }
        sensors.startImu(rateHz: 100.0)
    }

    // MARK: - Stage 2: 6-Position Manual Accelerometer Calibration
    func startSixPosCalibration() {
        stopCurrentOperation()
        mode = .calib6Pos
        sixPosResult = nil
        sixPosCapturedFaces = [:]
        calibProgress = 0.0
        calibStatusText = "请依次将 iPhone 稳放于 6 个正反面（屏幕朝上/下、顶/底边立放、左/右边立放），每面静止保持 3 秒自动锁存"

        calibLock.lock()
        sixPosAccWin.removeAll()
        sixPosGyrWin.removeAll()
        sixPosHoldAcc.removeAll()
        sixPosHoldGyr.removeAll()
        sixPosHoldingFace = nil
        sixPosAccMeans.removeAll()
        sixPosGyrMeans.removeAll()
        calibLock.unlock()

        sensors.onImuSample = { [weak self] _, ax, ay, az, gx, gy, gz in
            guard let self = self else { return }
            self.calibLock.lock()
            self.sixPosAccWin.append([ax, ay, az])
            self.sixPosGyrWin.append([gx, gy, gz])
            if self.sixPosAccWin.count < 30 {
                self.calibLock.unlock()
                return
            }
            let winAcc = self.sixPosAccWin
            let winGyr = self.sixPosGyrWin
            self.sixPosAccWin.removeAll(keepingCapacity: true)
            self.sixPosGyrWin.removeAll(keepingCapacity: true)

            let am = Self.mean3(winAcc)
            let aStd = Self.stdNorm3(winAcc, mean: am)
            let gStd = Self.stdNorm3(winGyr, mean: Self.mean3(winGyr))
            let gNorm = Self.norm3(Self.mean3(winGyr))

            let absV = [abs(am[0]), abs(am[1]), abs(am[2])]
            let axIdx = absV[0] >= absV[1] && absV[0] >= absV[2] ? 0 : (absV[1] >= absV[2] ? 1 : 2)
            let domVal = am[axIdx]
            let face = (domVal >= 0 ? "+" : "-") + ["X", "Y", "Z"][axIdx]
            let aligned = abs(domVal) > 7.8
            let still = aStd < 0.16 && gStd < 0.035 && gNorm < 0.12

            var finishedAll = false
            var allAccOrdered: [[NSNumber]] = []
            var allGyrOrdered: [[NSNumber]] = []
            var statusMsg = ""

            if aligned && still && self.sixPosAccMeans[face] == nil {
                if self.sixPosHoldingFace == face {
                    self.sixPosHoldAcc.append(contentsOf: winAcc)
                    self.sixPosHoldGyr.append(contentsOf: winGyr)
                } else {
                    self.sixPosHoldingFace = face
                    self.sixPosHoldAcc = winAcc
                    self.sixPosHoldGyr = winGyr
                }
                let held = self.sixPosHoldAcc.count
                if held >= 300 {
                    let meanA = Self.mean3(self.sixPosHoldAcc)
                    let meanG = Self.mean3(self.sixPosHoldGyr)
                    self.sixPosAccMeans[face] = meanA
                    self.sixPosGyrMeans[face] = meanG
                    self.sixPosHoldingFace = nil
                    self.sixPosHoldAcc.removeAll()
                    self.sixPosHoldGyr.removeAll()
                    statusMsg = "已采集 \(face) 面（\(self.sixPosAccMeans.count)/6）！请翻至下一面"
                    if self.sixPosAccMeans.count == 6 {
                        finishedAll = true
                        let order = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]
                        allAccOrdered = order.map { f in (self.sixPosAccMeans[f] ?? [0,0,0]).map { NSNumber(value: $0) } }
                        allGyrOrdered = order.map { f in (self.sixPosGyrMeans[f] ?? [0,0,0]).map { NSNumber(value: $0) } }
                    }
                } else {
                    statusMsg = "锁定 \(face) 面中，请保持完全静止（\(Int(Double(held)/3.0))%）..."
                }
            } else {
                self.sixPosHoldingFace = nil
                self.sixPosHoldAcc.removeAll()
                self.sixPosHoldGyr.removeAll()
                statusMsg = self.sixPosAccMeans[face] != nil
                    ? "当前 \(face) 面已采过，请翻转到未采集的面"
                    : "请将手机某一面稳放桌面保持静止..."
            }
            let capturedSnap = self.sixPosAccMeans
            self.calibLock.unlock()

            Task { @MainActor in
                self.sixPosLiveAcc = am
                self.sixPosLiveFace = face
                self.sixPosCapturedFaces = capturedSnap
                self.calibProgress = Double(capturedSnap.count) / 6.0
                self.calibStatusText = statusMsg
            }

            if finishedAll {
                DispatchQueue.global(qos: .userInitiated).async {
                    let res = OVBridge.solveImu6Pos(withFaceAccMeans: allAccOrdered,
                                                    faceGyrMeans: allGyrOrdered,
                                                    gravityMag: 9.80665)
                    Task { @MainActor in
                        self.stopCurrentOperation()
                        self.sixPosResult = res
                        self.calibProgress = 1.0
                        self.calibStatusText = res.message
                        if res.ok {
                            var p = CalibrationStore.shared.profile
                            p.calibrated6Pos = true
                            p.accelBias = res.accelBias.map { $0.doubleValue }
                            p.accelScale = res.accelScale.map { $0.doubleValue }
                            p.gyroBias = res.gyroBias.map { $0.doubleValue }
                            CalibrationStore.shared.save(p, activeLens: self.selectedLens, fps: self.selectedFps)
                            self.profile = p
                        }
                    }
                }
            }
        }
        sensors.startImu(rateHz: 100.0)
    }

    // MARK: - Stage 3: Checkerboard Camera Intrinsics Calibration
    func applyAppleFactoryIntrinsics() {
        guard let intr = liveFactoryIntrinsics, intr.count == 4 else {
            calibStatusText = "请先启动一次相机或棋盘格预览以读取 Apple 出厂内参矩阵"
            return
        }
        var p = CalibrationStore.shared.profile
        var lc = p.lensCalib(for: selectedLens)
        lc.width = 640; lc.height = 480
        lc.fx = intr[0]; lc.fy = intr[1]; lc.cx = intr[2]; lc.cy = intr[3]
        lc.k1 = 0; lc.k2 = 0; lc.p1 = 0; lc.p2 = 0
        lc.distortionModel = "radtan"
        lc.calibratedIntrinsics = true
        p.setLensCalib(lc, for: selectedLens)
        CalibrationStore.shared.save(p, activeLens: selectedLens, fps: selectedFps)
        profile = p
        calibStatusText = String(format: "已写入 Apple 出厂内参（0.5× 强烈建议用棋盘格标定 equidistant 鱼眼畸变）：fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
                                 lc.fx, lc.fy, lc.cx, lc.cy)
    }

    func startCheckerboardCalibration() {
        stopCurrentOperation()
        cbResult = nil
        cbCapturedCount = 0
        calibProgress = 0.0
        let lensNow = selectedLens
        let useFisheye = (lensNow == .ultraWide)
        calibStatusText = "将 \(cbCols)×\(cbRows) 棋盘格对准 \(lensNow.shortLabel) 镜头（\(useFisheye ? "equidistant 广角鱼眼模型" : "radtan 模型")），每到一个角度停稳半秒自动抓拍..."

        calibLock.lock()
        cbViews.removeAll()
        cbLastCaptureTime = 0
        cbLastCenter = nil
        cbPrevFrameCenter = nil
        cbBusy = false
        calibLock.unlock()

        SensorManager.requestCameraPermission { [weak self] granted in
            guard let self = self, granted else {
                self?.lastError = "需要相机权限进行内参标定"
                return
            }
            self.mode = .calibCheckerboard
            let cols = self.cbCols
            let rows = self.cbRows
            let target = self.cbTargetViews
            let sqM = self.cbSquareMm / 1000.0

            self.sensors.onCameraFrame = { [weak self] pb, ts, _, factoryIntr in
                guard let self = self else { return }
                if let intr = factoryIntr {
                    Task { @MainActor in self.liveFactoryIntrinsics = intr }
                }
                self.calibLock.lock()
                if self.cbBusy {
                    self.calibLock.unlock()
                    return
                }
                self.cbBusy = true
                let lastT = self.cbLastCaptureTime
                let lastC = self.cbLastCenter
                let prevC = self.cbPrevFrameCenter
                let curViewsCount = self.cbViews.count
                self.calibLock.unlock()

                let w = CVPixelBufferGetWidth(pb)
                let h = CVPixelBufferGetHeight(pb)
                let det = OVBridge.detectCheckerboard(onPixelBuffer: pb, cols: cols, rows: rows, renderPreview: true)

                var shouldSolve = false
                var viewsCopy: [[NSNumber]] = []
                var capturedNow = curViewsCount
                var isStill = false

                if det.found {
                    if let pc = prevC {
                        isStill = hypot(det.centerX - pc.0, det.centerY - pc.1) < 2.5
                    }
                    self.calibLock.lock()
                    self.cbPrevFrameCenter = (det.centerX, det.centerY)
                    self.calibLock.unlock()
                } else {
                    self.calibLock.lock()
                    self.cbPrevFrameCenter = nil
                    self.calibLock.unlock()
                }

                if det.found && isStill && (ts - lastT) >= 0.85 {
                    let movedEnough: Bool
                    if let lc = lastC {
                        movedEnough = hypot(det.centerX - lc.0, det.centerY - lc.1) > 26.0 || (ts - lastT) > 2.4
                    } else {
                        movedEnough = true
                    }
                    if movedEnough {
                        self.calibLock.lock()
                        self.cbViews.append(det.cornersXY)
                        self.cbLastCaptureTime = ts
                        self.cbLastCenter = (det.centerX, det.centerY)
                        self.cbImgWidth = w
                        self.cbImgHeight = h
                        capturedNow = self.cbViews.count
                        if capturedNow >= target {
                            shouldSolve = true
                            viewsCopy = self.cbViews
                        }
                        self.calibLock.unlock()
                    }
                }

                self.calibLock.lock()
                self.cbBusy = false
                self.calibLock.unlock()

                let img = det.previewJpeg.flatMap { UIImage(data: $0) }
                Task { @MainActor in
                    self.calibPreviewImage = img
                    self.cbCapturedCount = capturedNow
                    self.calibProgress = min(1.0, Double(capturedNow) / Double(target))
                    if shouldSolve {
                        self.calibStatusText = useFisheye ? "正在解算 equidistant 广角鱼眼内参与畸变..." : "正在解算针孔内参 + radtan 畸变..."
                    } else if det.found {
                        self.calibStatusText = isStill
                            ? "画面已稳！已采集 \(capturedNow)/\(target) 张（请换新角度或四角并稍停稳）"
                            : "检测到棋盘格（移动中，稍停稳半秒即可清晰抓拍 · \(capturedNow)/\(target)）"
                    }
                }

                if shouldSolve {
                    DispatchQueue.global(qos: .userInitiated).async {
                        let res = OVBridge.solveCameraIntrinsics(withViews: viewsCopy,
                                                                 width: w, height: h,
                                                                 cols: cols, rows: rows,
                                                                 squareSizeM: sqM,
                                                                 isFisheye: useFisheye)
                        Task { @MainActor in
                            self.stopCurrentOperation()
                            self.cbResult = res
                            self.calibProgress = 1.0
                            self.calibStatusText = res.message
                            if res.ok {
                                var p = CalibrationStore.shared.profile
                                var lc = p.lensCalib(for: lensNow)
                                lc.calibratedIntrinsics = true
                                lc.distortionModel = useFisheye ? "equidistant" : "radtan"
                                lc.width = res.width; lc.height = res.height
                                lc.fx = res.fx; lc.fy = res.fy; lc.cx = res.cx; lc.cy = res.cy
                                lc.k1 = res.k1; lc.k2 = res.k2; lc.p1 = res.p1; lc.p2 = res.p2
                                lc.rmsePx = res.rmsePx
                                p.setLensCalib(lc, for: lensNow)
                                CalibrationStore.shared.save(p, activeLens: lensNow, fps: self.selectedFps)
                                self.profile = p
                            }
                        }
                    }
                }
            }
            self.sensors.startCamera(lens: lensNow, fps: 12, focusLensPosition: 0.58)
        }
    }

    // MARK: - Stage 4: Manual Camera-IMU Rotation (T_imu_cam) & Time-Offset (t_d)
    func startCamImuSyncCalibration(durationSeconds: Int = 16) {
        stopCurrentOperation()
        syncResult = nil
        syncFrameCount = 0
        syncImuCount = 0
        calibProgress = 0.0
        calibStatusText = "对准纹理丰富场景（1–2米），原地平稳做 Pitch / Yaw / Roll 三轴旋转（\(durationSeconds)秒）..."

        bridge.resetCamImuCalibBuffer()

        SensorManager.requestCameraPermission { [weak self] granted in
            guard let self = self, granted else {
                self?.lastError = "需要相机权限进行相机-IMU 外参标定"
                return
            }
            self.mode = .calibCamImu
            let startTime = Date()

            self.sensors.onImuSample = { [weak self] ts, ax, ay, az, gx, gy, gz in
                self?.bridge.appendCamImuCalibImuTimestamp(ts, ax: ax, ay: ay, az: az, gx: gx, gy: gy, gz: gz)
            }
            self.sensors.onCameraFrame = { [weak self] pb, ts, _, factoryIntr in
                guard let self = self else { return }
                self.bridge.appendCamImuCalibFramePixelBuffer(pb, timestamp: ts)
                if let intr = factoryIntr {
                    Task { @MainActor in self.liveFactoryIntrinsics = intr }
                }
            }

            self.sensors.startImu(rateHz: 100.0)
            self.sensors.startCamera(lens: self.selectedLens, fps: 20)

            self.pollTimer = Timer.scheduledTimer(withTimeInterval: 0.25, repeats: true) { [weak self] _ in
                Task { @MainActor in
                    guard let self = self, self.mode == .calibCamImu else { return }
                    let el = Date().timeIntervalSince(startTime)
                    self.syncFrameCount = self.bridge.camImuCalibFrameCount()
                    self.syncImuCount = self.bridge.camImuCalibImuCount()
                    self.calibProgress = min(1.0, el / Double(durationSeconds))
                    self.calibStatusText = String(format: "采集中 %.1f / %ds（相机 %d 帧 · IMU %d 帧）请持续三轴旋转！",
                                                  min(el, Double(durationSeconds)), durationSeconds,
                                                  self.syncFrameCount, self.syncImuCount)
                    if el >= Double(durationSeconds) {
                        self.finishCamImuSyncCalibration()
                    }
                }
            }
        }
    }

    private func finishCamImuSyncCalibration() {
        pollTimer?.invalidate(); pollTimer = nil
        sensors.onImuSample = nil; sensors.onCameraFrame = nil
        sensors.stopCamera(); sensors.stopImu()
        calibStatusText = "正在计算 KLT 光流旋转角速度、互相关时偏 td 与 SVD 外参矩阵..."

        let p = CalibrationStore.shared.profile
        var lc = p.lensCalib(for: selectedLens)
        if !lc.calibratedIntrinsics, let fi = liveFactoryIntrinsics, fi.count == 4 {
            lc.fx = fi[0]; lc.fy = fi[1]; lc.cx = fi[2]; lc.cy = fi[3]
        }
        let gb = p.gyroBias.map { NSNumber(value: $0) }
        let intr = [lc.fx, lc.fy, lc.cx, lc.cy].map { NSNumber(value: $0) }
        let dist = [lc.k1, lc.k2, lc.p1, lc.p2].map { NSNumber(value: $0) }
        let lens = selectedLens
        let useFisheye = (lc.resolvedDistortionModel(for: lens) == "equidistant")
        let localBridge = self.bridge

        DispatchQueue.global(qos: .userInitiated).async {
            let res = localBridge.solveCamImuCalib(withGyroBias: gb,
                                                   intrinsics: intr,
                                                   distortion: dist,
                                                   snapToOrtho: false,
                                                   isFisheye: useFisheye)
            Task { @MainActor in
                self.mode = .idle
                self.syncResult = res
                self.calibProgress = 1.0
                self.calibStatusText = res.message
                if res.ok {
                    var updated = CalibrationStore.shared.profile
                    var ulc = updated.lensCalib(for: lens)
                    ulc.calibratedCamImu = true
                    ulc.rIcRowMajor = res.rIcRowMajor.map { $0.doubleValue }
                    ulc.timeshiftCamImuS = res.timeshiftCamImuS
                    ulc.syncCorrR = res.magCorrelation
                    if !ulc.calibratedIntrinsics, let fi = self.liveFactoryIntrinsics, fi.count == 4 {
                        ulc.fx = fi[0]; ulc.fy = fi[1]; ulc.cx = fi[2]; ulc.cy = fi[3]
                    }
                    updated.setLensCalib(ulc, for: lens)
                    CalibrationStore.shared.save(updated, activeLens: lens, fps: self.selectedFps)
                    self.profile = updated
                }
            }
        }
    }

    // MARK: - Trajectory History & TUM Loading
    func refreshSavedTrajs() {
        let dir = CalibrationStore.shared.logsDir
        let fm = FileManager.default
        guard let urls = try? fm.contentsOfDirectory(at: dir, includingPropertiesForKeys: [.contentModificationDateKey, .fileSizeKey]) else {
            savedTrajs = []
            return
        }
        let df = DateFormatter()
        df.locale = Locale(identifier: "en_US_POSIX")
        df.dateFormat = "MM-dd HH:mm:ss"

        var items: [SavedTrajInfo] = []
        for u in urls where u.pathExtension == "txt" {
            guard let text = try? String(contentsOf: u, encoding: .utf8) else { continue }
            let count = text.split(separator: "\n").filter { !$0.hasPrefix("#") && !$0.isEmpty }.count
            if count < 2 { continue }
            let vals = try? u.resourceValues(forKeys: [.contentModificationDateKey])
            let dt = vals?.contentModificationDate ?? Date()
            items.append(SavedTrajInfo(name: u.lastPathComponent, url: u, poseCount: count, mtimeText: df.string(from: dt)))
        }
        items.sort { $0.name > $1.name }
        savedTrajs = items
    }

    func loadTumTrajectory(name: String) -> [TrajPose] {
        let u = CalibrationStore.shared.logsDir.appendingPathComponent(name)
        guard let text = try? String(contentsOf: u, encoding: .utf8) else { return [] }
        var raw: [[Double]] = []
        for ln in text.split(separator: "\n") {
            if ln.hasPrefix("#") { continue }
            let toks = ln.split(whereSeparator: { $0 == " " || $0 == "\t" })
            if toks.count >= 8 {
                let nums = toks.prefix(8).compactMap { Double($0) }
                if nums.count == 8 { raw.append(nums) }
            }
        }
        guard let first = raw.first else { return [] }
        let t0 = first[0]
        var out: [TrajPose] = []
        out.reserveCapacity(raw.count)
        for i in 0..<raw.count {
            let r = raw[i]
            let spd: Double
            if i == 0 {
                spd = 0.0
            } else {
                let p = raw[i - 1]
                let dt = max(r[0] - p[0], 1e-3)
                spd = sqrt(pow(r[1]-p[1], 2) + pow(r[2]-p[2], 2) + pow(r[3]-p[3], 2)) / dt
            }
            out.append(TrajPose(id: i, tRel: r[0] - t0, timestamp: r[0],
                                x: r[1], y: r[2], z: r[3],
                                qx: r[4], qy: r[5], qz: r[6], qw: r[7], speed: spd))
        }
        return out
    }

    func webCalibPayload() -> [String: Any] {
        let store = CalibrationStore.shared
        let profData = (try? JSONEncoder().encode(store.profile)) ?? Data()
        let profObj = (try? JSONSerialization.jsonObject(with: profData)) ?? [:]
        let imucamYaml = (try? String(contentsOfFile: store.kalibrImuCamPath, encoding: .utf8)) ?? ""
        let imuYaml = (try? String(contentsOfFile: store.kalibrImuPath, encoding: .utf8)) ?? ""
        return [
            "active_lens": selectedLens.rawValue,
            "profile": profObj,
            "kalibr_imucam_yaml": imucamYaml,
            "kalibr_imu_yaml": imuYaml
        ]
    }

    // MARK: - Thread-safe Web Server Accessors
    nonisolated func webStatusPayload(since: Int) -> [String: Any] {
        webMirrorLock.lock()
        let st = mirrorSnapshotDict
        let total = mirrorTrajRows.count
        let newPts: [[Double]] = since < total ? Array(mirrorTrajRows[since..<total]) : []
        let hasFrame = mirrorJpeg != nil
        webMirrorLock.unlock()

        let running = (st["running"] as? Bool) ?? false
        return [
            "running": running,
            "traj_file": "",
            "state": st,
            "total_pts": total,
            "since": since,
            "new_pts": newPts,
            "has_frame": hasFrame
        ]
    }

    nonisolated func webLatestJpeg() -> (Data, UInt64)? {
        webMirrorLock.lock()
        defer { webMirrorLock.unlock() }
        guard let d = mirrorJpeg else { return nil }
        return (d, mirrorJpegSeq)
    }

    // MARK: - Math Helpers
    static func quatToEulerDeg(qx: Double, qy: Double, qz: Double, qw: Double) -> [Double] {
        let sinr = 2.0 * (qw * qx + qy * qz)
        let cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
        let roll = atan2(sinr, cosr) * 180.0 / .pi

        let sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
        let pitch = asin(sinp) * 180.0 / .pi

        let siny = 2.0 * (qw * qz + qx * qy)
        let cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        let yaw = atan2(siny, cosy) * 180.0 / .pi
        return [roll, pitch, yaw]
    }

    private static func mean3(_ arr: [[Double]]) -> [Double] {
        guard !arr.isEmpty else { return [0, 0, 0] }
        var s = [0.0, 0.0, 0.0]
        for v in arr { s[0] += v[0]; s[1] += v[1]; s[2] += v[2] }
        let inv = 1.0 / Double(arr.count)
        return [s[0] * inv, s[1] * inv, s[2] * inv]
    }

    private static func norm3(_ v: [Double]) -> Double {
        sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    }

    private static func stdNorm3(_ arr: [[Double]], mean: [Double]) -> Double {
        guard arr.count > 1 else { return 0.0 }
        var s = 0.0
        for v in arr {
            let d0 = v[0] - mean[0], d1 = v[1] - mean[1], d2 = v[2] - mean[2]
            s += d0 * d0 + d1 * d1 + d2 * d2
        }
        return sqrt(s / Double(arr.count))
    }
}
