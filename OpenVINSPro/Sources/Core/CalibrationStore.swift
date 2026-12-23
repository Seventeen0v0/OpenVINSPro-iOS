import Foundation

enum CameraLensOption: String, CaseIterable, Identifiable, Codable {
    case ultraWide = "ultrawide"
    case wide = "wide"

    var id: String { rawValue }
    var displayName: String {
        switch self {
        case .ultraWide: return "0.5× 超广角 (无OIS · 推荐)"
        case .wide: return "1× 广角主摄 (锁定对焦)"
        }
    }
    var shortLabel: String {
        switch self {
        case .ultraWide: return "0.5×"
        case .wide: return "1×"
        }
    }
}

struct CalibrationProfile: Codable {
    var imuRateHz: Double = 100.0
    var gravityMag: Double = 9.80665

    // Stage 1: Static IMU
    var calibratedStatic: Bool = false
    var gyroBias: [Double] = [0.0, 0.0, 0.0]
    var gyroNoiseOv: Double = 2.0e-3
    var gyroRwOv: Double = 1.5e-4
    var accelNoiseOv: Double = 2.0e-2
    var accelRwOv: Double = 2.0e-3

    // Stage 2: 6-Position Accel
    var calibrated6Pos: Bool = false
    var accelBias: [Double] = [0.0, 0.0, 0.0]
    var accelScale: [Double] = [1.0, 1.0, 1.0]

    // Stage 3: Camera Intrinsics (per-lens stored independently!)
    struct LensCalibration: Codable {
        var calibratedIntrinsics: Bool = false
        var calibratedCamImu: Bool = false
        var width: Int = 640
        var height: Int = 480
        var fx: Double = 360.0
        var fy: Double = 360.0
        var cx: Double = 320.0
        var cy: Double = 240.0
        var k1: Double = 0.0
        var k2: Double = 0.0
        var p1: Double = 0.0
        var p2: Double = 0.0
        var rmsePx: Double = 0.0
        // Default iPhone rear native sensor buffer -> CoreMotion IMU rotation (R_IC = T_imu_cam top-left 3x3)
        // Native buffer +X_cam = -Y_imu, +Y_cam = -X_imu, +Z_cam = -Z_imu
        var rIcRowMajor: [Double] = [
            0.0, -1.0,  0.0,
           -1.0,  0.0,  0.0,
            0.0,  0.0, -1.0
        ]
        var tIc: [Double] = [0.0, 0.0, 0.0]
        var timeshiftCamImuS: Double = 0.008
        var syncCorrR: Double = 0.0
    }

    var ultraWide: LensCalibration = LensCalibration(
        fx: 290.0, fy: 290.0, cx: 320.0, cy: 240.0
    )
    var wide: LensCalibration = LensCalibration(
        fx: 520.0, fy: 520.0, cx: 320.0, cy: 240.0
    )

    func lensCalib(for lens: CameraLensOption) -> LensCalibration {
        lens == .ultraWide ? ultraWide : wide
    }

    mutating func setLensCalib(_ cal: LensCalibration, for lens: CameraLensOption) {
        if lens == .ultraWide { ultraWide = cal } else { wide = cal }
    }
}

final class CalibrationStore {
    static let shared = CalibrationStore()

    let docsDir: URL
    let configDir: URL
    let logsDir: URL
    let profileURL: URL

    private(set) var profile: CalibrationProfile

    private init() {
        let fm = FileManager.default
        docsDir = fm.urls(for: .documentDirectory, in: .userDomainMask)[0]
        configDir = docsDir.appendingPathComponent("Config", isDirectory: true)
        logsDir = docsDir.appendingPathComponent("Logs", isDirectory: true)
        profileURL = configDir.appendingPathComponent("calibration_profile.json")

        try? fm.createDirectory(at: configDir, withIntermediateDirectories: true)
        try? fm.createDirectory(at: logsDir, withIntermediateDirectories: true)

        if let data = try? Data(contentsOf: profileURL),
           let loaded = try? JSONDecoder().decode(CalibrationProfile.self, from: data) {
            profile = loaded
        } else {
            profile = CalibrationProfile()
        }
        writeOpenVINSYamlFiles(for: .ultraWide, fps: 20)
    }

    var estimatorConfigPath: String { configDir.appendingPathComponent("estimator_config.yaml").path }
    var imuCalibPath: String { configDir.appendingPathComponent("imu_calib.yaml").path }
    var kalibrImuPath: String { configDir.appendingPathComponent("kalibr_imu_chain.yaml").path }
    var kalibrImuCamPath: String { configDir.appendingPathComponent("kalibr_imucam_chain.yaml").path }

    func save(_ updated: CalibrationProfile, activeLens: CameraLensOption, fps: Int = 20) {
        profile = updated
        if let data = try? JSONEncoder().encode(profile) {
            try? data.write(to: profileURL, options: .atomic)
        }
        writeOpenVINSYamlFiles(for: activeLens, fps: fps)
    }

    /// Generate all 4 OpenVINS YAML files with strict OpenCV %YAML:1.0 formatting (no colons inside comments!).
    func writeOpenVINSYamlFiles(for lens: CameraLensOption, fps: Int) {
        let p = profile
        let lc = p.lensCalib(for: lens)

        // 1. Runtime IMU pre-calibration file (read by OpenVINSEngine.cpp)
        let imuCalibYaml = """
        imu_model: iPhone15Pro_CoreMotion
        rate_hz: \(Int(p.imuRateHz))
        gravity_mag: \(String(format: "%.5f", p.gravityMag))
        calibrated_static: \(p.calibratedStatic ? "true" : "false")
        calibrated_6pos: \(p.calibrated6Pos ? "true" : "false")
        gyro_bias: [\(String(format: "%+.8f", p.gyroBias[0])), \(String(format: "%+.8f", p.gyroBias[1])), \(String(format: "%+.8f", p.gyroBias[2]))]
        accel_bias: [\(String(format: "%+.8f", p.accelBias[0])), \(String(format: "%+.8f", p.accelBias[1])), \(String(format: "%+.8f", p.accelBias[2]))]
        accel_scale: [\(String(format: "%.8f", p.accelScale[0])), \(String(format: "%.8f", p.accelScale[1])), \(String(format: "%.8f", p.accelScale[2]))]
        accel_matrix:
          - [\(String(format: "%+.8f", p.accelScale[0])), +0.00000000, +0.00000000]
          - [+0.00000000, \(String(format: "%+.8f", p.accelScale[1])), +0.00000000]
          - [+0.00000000, +0.00000000, \(String(format: "%+.8f", p.accelScale[2]))]
        """
        try? imuCalibYaml.write(toFile: imuCalibPath, atomically: true, encoding: .utf8)

        // 2. kalibr_imu_chain.yaml
        let kalibrImuYaml = """
        %YAML:1.0 # OpenCV FileStorage header

        imu0:
          T_i_b:
            - [1.0, 0.0, 0.0, 0.0]
            - [0.0, 1.0, 0.0, 0.0]
            - [0.0, 0.0, 1.0, 0.0]
            - [0.0, 0.0, 0.0, 1.0]
          accelerometer_noise_density: \(String(format: "%.6e", p.accelNoiseOv))
          accelerometer_random_walk: \(String(format: "%.6e", p.accelRwOv))
          gyroscope_noise_density: \(String(format: "%.6e", p.gyroNoiseOv))
          gyroscope_random_walk: \(String(format: "%.6e", p.gyroRwOv))
          rostopic: /imu0
          time_offset: 0.0
          update_rate: \(String(format: "%.1f", p.imuRateHz))
        """
        try? kalibrImuYaml.write(toFile: kalibrImuPath, atomically: true, encoding: .utf8)

        // 3. kalibr_imucam_chain.yaml
        let r = lc.rIcRowMajor
        let t = lc.tIc
        let kalibrImuCamYaml = """
        %YAML:1.0 # OpenCV FileStorage header

        cam0:
          T_imu_cam:
            - [\(String(format: "%+.8f", r[0])), \(String(format: "%+.8f", r[1])), \(String(format: "%+.8f", r[2])), \(String(format: "%+.6f", t[0]))]
            - [\(String(format: "%+.8f", r[3])), \(String(format: "%+.8f", r[4])), \(String(format: "%+.8f", r[5])), \(String(format: "%+.6f", t[1]))]
            - [\(String(format: "%+.8f", r[6])), \(String(format: "%+.8f", r[7])), \(String(format: "%+.8f", r[8])), \(String(format: "%+.6f", t[2]))]
            - [0.0, 0.0, 0.0, 1.0]
          cam_overlaps: []
          camera_model: pinhole
          distortion_coeffs: [\(String(format: "%.8f", lc.k1)), \(String(format: "%.8f", lc.k2)), \(String(format: "%.8f", lc.p1)), \(String(format: "%.8f", lc.p2))]
          distortion_model: radtan
          intrinsics: [\(String(format: "%.6f", lc.fx)), \(String(format: "%.6f", lc.fy)), \(String(format: "%.6f", lc.cx)), \(String(format: "%.6f", lc.cy))]
          resolution: [\(lc.width), \(lc.height)]
          rostopic: /cam0/image_raw
          timeshift_cam_imu: \(String(format: "%+.6f", lc.timeshiftCamImuS))
        """
        try? kalibrImuCamYaml.write(toFile: kalibrImuCamPath, atomically: true, encoding: .utf8)

        // 4. estimator_config.yaml tuned for A17 Pro (640x480 @ 20-30Hz, online td + extrinsics + intrinsics)
        let estimatorYaml = """
        %YAML:1.0 # OpenCV FileStorage header

        verbosity: "WARNING"

        use_fej: true
        integration: "rk4"
        use_stereo: false
        max_cameras: 1

        calib_cam_extrinsics: true
        calib_cam_intrinsics: true
        calib_cam_timeoffset: true
        calib_imu_intrinsics: false
        calib_imu_g_sensitivity: false

        max_clones: 15
        max_slam: 45
        max_slam_in_update: 25
        max_msckf_in_update: 45
        dt_slam_delay: 1

        gravity_mag: \(String(format: "%.5f", p.gravityMag))

        feat_rep_msckf: "GLOBAL_3D"
        feat_rep_slam: "ANCHORED_MSCKF_INVERSE_DEPTH"
        feat_rep_aruco: "ANCHORED_MSCKF_INVERSE_DEPTH"

        fi_triangulate_1d: false
        fi_refine_features: true
        fi_max_runs: 5
        fi_min_dist: 0.10
        fi_max_dist: 60.0
        fi_max_baseline: 60.0
        fi_max_cond_number: 25000.0

        try_zupt: true
        zupt_chi2_multipler: 2
        zupt_max_velocity: 0.20
        zupt_noise_multiplier: 10
        zupt_max_disparity: 1.5
        zupt_only_at_beginning: false

        init_window_time: 1.5
        init_imu_thresh: 1.0
        init_max_disparity: 12.0
        init_max_features: 120

        init_dyn_use: false
        init_dyn_mle_opt_calib: false
        init_dyn_mle_max_iter: 30
        init_dyn_mle_max_time: 0.05
        init_dyn_mle_max_threads: 2
        init_dyn_num_pose: 6
        init_dyn_min_deg: 10.0
        init_dyn_inflation_ori: 10
        init_dyn_inflation_vel: 100
        init_dyn_inflation_bg: 10
        init_dyn_inflation_ba: 100
        init_dyn_min_rec_cond: 1e-12
        init_dyn_bias_g: [ 0.0, 0.0, 0.0 ]
        init_dyn_bias_a: [ 0.0, 0.0, 0.0 ]

        record_timing_information: false
        record_timing_filepath: "/tmp/traj_timing.txt"
        save_total_state: false
        filepath_est: "/tmp/ov_estimate.txt"
        filepath_std: "/tmp/ov_estimate_std.txt"
        filepath_gt: "/tmp/ov_groundtruth.txt"

        use_klt: true
        num_pts: 220
        fast_threshold: 12
        grid_x: 6
        grid_y: 5
        min_px_dist: 12
        knn_ratio: 0.70
        track_frequency: \(String(format: "%.1f", Double(fps)))
        downsample_cameras: false
        num_opencv_threads: 2
        histogram_method: "CLAHE"

        use_aruco: false
        num_aruco: 1024
        downsize_aruco: true

        up_msckf_sigma_px: 1.8
        up_msckf_chi2_multipler: 2.0
        up_slam_sigma_px: 1.8
        up_slam_chi2_multipler: 2.0
        up_aruco_sigma_px: 1
        up_aruco_chi2_multipler: 1

        use_mask: false

        relative_config_imu: "kalibr_imu_chain.yaml"
        relative_config_imucam: "kalibr_imucam_chain.yaml"
        """
        try? estimatorYaml.write(toFile: estimatorConfigPath, atomically: true, encoding: .utf8)
    }
}
