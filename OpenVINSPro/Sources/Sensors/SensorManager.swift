import AVFoundation
import CoreMedia
import CoreMotion
import Foundation
import simd

/// Synchronized iPhone 15 Pro Camera (640x480 Y-plane grayscale, Ultra-Wide 0.5x or Wide 1x)
/// + CoreMotion 100Hz raw 6-axis IMU driver on unified Mach uptime clock.
final class SensorManager: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    typealias ImuHandler = (_ timestamp: Double, _ ax: Double, _ ay: Double, _ az: Double,
                            _ gx: Double, _ gy: Double, _ gz: Double) -> Void
    typealias CameraHandler = (_ pixelBuffer: CVPixelBuffer, _ timestamp: Double,
                               _ exposureMs: Double, _ factoryIntrinsics: [Double]?) -> Void

    var onImuSample: ImuHandler?
    var onCameraFrame: CameraHandler?

    private let motionManager = CMMotionManager()
    private let imuQueue: OperationQueue = {
        let q = OperationQueue()
        q.name = "com.openvinspro.imu"
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInteractive
        return q
    }()

    private let camSession = AVCaptureSession()
    private let camQueue = DispatchQueue(label: "com.openvinspro.cam", qos: .userInteractive)
    private var activeDevice: AVCaptureDevice?
    private var isCameraRunning = false
    private var isImuRunning = false

    // Latest accel buffer for pairing with 100Hz gyro into strictly monotonic 6-axis packets
    private let accLock = NSLock()
    private var accBuffer: [(t: Double, x: Double, y: Double, z: Double)] = []
    private var lastEmittedImuTs: Double = -1.0

    private static let gravityMag: Double = 9.80665

    // MARK: - Permissions
    static func requestCameraPermission(completion: @escaping (Bool) -> Void) {
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            completion(true)
        case .notDetermined:
            AVCaptureDevice.requestAccess(for: .video) { granted in
                DispatchQueue.main.async { completion(granted) }
            }
        default:
            completion(false)
        }
    }

    // MARK: - IMU (100 Hz Raw Accel + Gyro, Apple -g converted to OpenVINS +g specific force)
    func startImu(rateHz: Double = 100.0) {
        guard !isImuRunning else { return }
        guard motionManager.isAccelerometerAvailable, motionManager.isGyroAvailable else { return }

        let interval = 1.0 / max(20.0, min(100.0, rateHz))
        motionManager.accelerometerUpdateInterval = interval
        motionManager.gyroUpdateInterval = interval

        accLock.lock()
        accBuffer.removeAll(keepingCapacity: true)
        lastEmittedImuTs = -1.0
        accLock.unlock()

        isImuRunning = true

        motionManager.startAccelerometerUpdates(to: imuQueue) { [weak self] data, _ in
            guard let self = self, let d = data else { return }
            // CRITICAL Apple CoreMotion sign convention:
            // Lying screen-up gives acceleration = (0, 0, -1g).
            // OpenVINS expects specific force f = a - g = (0, 0, +9.80665 m/s^2).
            let ax = -d.acceleration.x * Self.gravityMag
            let ay = -d.acceleration.y * Self.gravityMag
            let az = -d.acceleration.z * Self.gravityMag
            self.accLock.lock()
            self.accBuffer.append((d.timestamp, ax, ay, az))
            if self.accBuffer.count > 64 {
                self.accBuffer.removeFirst(self.accBuffer.count - 64)
            }
            self.accLock.unlock()
        }

        motionManager.startGyroUpdates(to: imuQueue) { [weak self] data, _ in
            guard let self = self, let d = data else { return }
            let ts = d.timestamp
            if ts <= self.lastEmittedImuTs { return }

            guard let acc = self.interpolatedAccel(at: ts) else { return }
            self.lastEmittedImuTs = ts
            self.onImuSample?(ts, acc.x, acc.y, acc.z,
                              d.rotationRate.x, d.rotationRate.y, d.rotationRate.z)
        }
    }

    func stopImu() {
        guard isImuRunning else { return }
        motionManager.stopAccelerometerUpdates()
        motionManager.stopGyroUpdates()
        isImuRunning = false
    }

    private func interpolatedAccel(at t: Double) -> (x: Double, y: Double, z: Double)? {
        accLock.lock()
        defer { accLock.unlock() }
        guard let last = accBuffer.last else { return nil }
        if abs(t - last.t) > 0.1 { return nil }
        if accBuffer.count == 1 || t >= last.t {
            return (last.x, last.y, last.z)
        }
        // Find bracketing accel samples if available
        for i in stride(from: accBuffer.count - 1, through: 1, by: -1) {
            let a1 = accBuffer[i]
            let a0 = accBuffer[i - 1]
            if t >= a0.t && t <= a1.t {
                let denom = max(a1.t - a0.t, 1e-6)
                let w = (t - a0.t) / denom
                return (a0.x + w * (a1.x - a0.x),
                        a0.y + w * (a1.y - a0.y),
                        a0.z + w * (a1.z - a0.z))
            }
        }
        let first = accBuffer[0]
        return (first.x, first.y, first.z)
    }

    // MARK: - Camera (640x480 Full-Range YUV420 Y-plane, OIS Off, GDC Off, Focus Locked, Exposure Capped)
    func startCamera(lens: CameraLensOption, fps: Int = 20, focusLensPosition: Float = 0.78, completion: ((Bool, String?) -> Void)? = nil) {
        camQueue.async { [weak self] in
            guard let self = self else { return }
            if self.isCameraRunning {
                self.camSession.stopRunning()
                self.isCameraRunning = false
            }

            self.camSession.beginConfiguration()
            self.camSession.sessionPreset = .vga640x480

            for inp in self.camSession.inputs { self.camSession.removeInput(inp) }
            for out in self.camSession.outputs { self.camSession.removeOutput(out) }

            let deviceType: AVCaptureDevice.DeviceType =
                (lens == .ultraWide) ? .builtInUltraWideCamera : .builtInWideAngleCamera

            guard let device = AVCaptureDevice.default(deviceType, for: .video, position: .back)
                    ?? AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back) else {
                self.camSession.commitConfiguration()
                DispatchQueue.main.async { completion?(false, "无法找到后置相机设备") }
                return
            }

            do {
                let input = try AVCaptureDeviceInput(device: device)
                guard self.camSession.canAddInput(input) else {
                    self.camSession.commitConfiguration()
                    DispatchQueue.main.async { completion?(false, "无法添加相机输入") }
                    return
                }
                self.camSession.addInput(input)

                let output = AVCaptureVideoDataOutput()
                output.videoSettings = [
                    kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
                ]
                output.alwaysDiscardsLateVideoFrames = true
                output.setSampleBufferDelegate(self, queue: self.camQueue)

                guard self.camSession.canAddOutput(output) else {
                    self.camSession.commitConfiguration()
                    DispatchQueue.main.async { completion?(false, "无法添加相机输出") }
                    return
                }
                self.camSession.addOutput(output)

                if let conn = output.connection(with: .video) {
                    if conn.isVideoStabilizationSupported {
                        conn.preferredVideoStabilizationMode = .off
                    }
                    if conn.isCameraIntrinsicMatrixDeliverySupported {
                        conn.isCameraIntrinsicMatrixDeliveryEnabled = true
                    }
                }

                // Lock framerate, focus, disable ISP distortion warp, and cap exposure to <=10ms to prevent motion blur
                try device.lockForConfiguration()
                if device.isGeometricDistortionCorrectionSupported {
                    device.isGeometricDistortionCorrectionEnabled = false
                }
                let ranges = device.activeFormat.videoSupportedFrameRateRanges
                let minRate = ranges.map { $0.minFrameRate }.min() ?? 10.0
                let maxRate = ranges.map { $0.maxFrameRate }.max() ?? 30.0
                let targetFps = Int(max(minRate, min(maxRate, Double(max(10, min(30, fps))))))
                let frameDur = CMTime(value: 1, timescale: CMTimeScale(targetFps))
                device.activeVideoMinFrameDuration = frameDur
                device.activeVideoMaxFrameDuration = frameDur
                if device.isFocusModeSupported(.locked) {
                    // Fixed focus prevents focal-length breathing during VIO
                    device.setFocusModeLocked(lensPosition: focusLensPosition, completionHandler: nil)
                }
                if device.isExposureModeSupported(.continuousAutoExposure) {
                    device.exposureMode = .continuousAutoExposure
                    // Cap indoor exposure to <=10ms (1/100s) so handheld turns stay sharp with low rolling-shutter skew
                    let capExp = CMTime(value: 1, timescale: 100)
                    let minExp = device.activeFormat.minExposureDuration
                    let maxExp = device.activeFormat.maxExposureDuration
                    if CMTimeCompare(capExp, minExp) >= 0 && CMTimeCompare(capExp, maxExp) <= 0 {
                        device.activeMaxExposureDuration = capExp
                    }
                }
                if device.isLowLightBoostSupported {
                    device.automaticallyEnablesLowLightBoostWhenAvailable = false
                }
                device.unlockForConfiguration()

                self.activeDevice = device
                self.camSession.commitConfiguration()
                self.camSession.startRunning()
                self.isCameraRunning = true
                DispatchQueue.main.async { completion?(true, nil) }
            } catch {
                self.camSession.commitConfiguration()
                DispatchQueue.main.async { completion?(false, error.localizedDescription) }
            }
        }
    }

    func stopCamera() {
        camQueue.async { [weak self] in
            guard let self = self, self.isCameraRunning else { return }
            self.camSession.stopRunning()
            self.isCameraRunning = false
        }
    }

    func captureOutput(_ output: AVCaptureOutput,
                       didOutput sampleBuffer: CMSampleBuffer,
                       from connection: AVCaptureConnection) {
        guard let pb = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let pts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sampleBuffer))
        let expSec = activeDevice.map { CMTimeGetSeconds($0.exposureDuration) } ?? 0.01
        // AVFoundation presentationTimeStamp on iPhone 15 Pro aligns closely with exposure center/readout
        // (adding +0.5*exp pushed td to -13ms in live testing); online td refines the small ~2-4ms residual.
        let tCam = pts

        var factoryIntr: [Double]? = nil
        if let attachment = CMGetAttachment(sampleBuffer,
                                            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
                                            attachmentModeOut: nil) as? Data,
           attachment.count >= MemoryLayout<matrix_float3x3>.size {
            let mat = attachment.withUnsafeBytes { $0.load(as: matrix_float3x3.self) }
            factoryIntr = [
                Double(mat.columns.0.x), // fx
                Double(mat.columns.1.y), // fy
                Double(mat.columns.2.x), // cx
                Double(mat.columns.2.y)  // cy
            ]
        }

        onCameraFrame?(pb, tCam, expSec * 1e3, factoryIntr)
    }
}
