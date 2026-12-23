#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ovpro {

struct ImuSampleRaw {
  double timestamp_s = 0.0;
  double ax = 0.0, ay = 0.0, az = 0.0;
  double gx = 0.0, gy = 0.0, gz = 0.0;
};

struct StaticImuCalibResult {
  bool ok = false;
  std::string message;
  double eff_rate_hz = 100.0;
  double duration_s = 0.0;
  std::array<double, 3> gyro_bias{0.0, 0.0, 0.0};
  std::array<double, 3> accel_mean{0.0, 0.0, 9.80665};
  double gyro_noise_raw = 0.0;
  double gyro_rw_raw = 0.0;
  double accel_noise_raw = 0.0;
  double accel_rw_raw = 0.0;
  // Inflated values for OpenVINS kalibr_imu_chain.yaml
  double gyro_noise_ov = 0.0;
  double gyro_rw_ov = 0.0;
  double accel_noise_ov = 0.0;
  double accel_rw_ov = 0.0;
  int motion_warnings = 0;
};

struct SixPosImuCalibResult {
  bool ok = false;
  std::string message;
  std::array<double, 3> accel_bias{0.0, 0.0, 0.0};
  std::array<double, 3> accel_scale{1.0, 1.0, 1.0};
  std::array<double, 3> gyro_bias{0.0, 0.0, 0.0};
  std::array<double, 6> raw_norms{0, 0, 0, 0, 0, 0}; // +X,-X,+Y,-Y,+Z,-Z
  std::array<double, 6> cal_norms{0, 0, 0, 0, 0, 0};
};

struct CheckerboardDetectResult {
  bool found = false;
  float center_x = 0.0f;
  float center_y = 0.0f;
  std::vector<float> corners_xy; // interleaved x0, y0, x1, y1, ...
  std::vector<uint8_t> preview_jpeg;
};

struct CameraIntrinsicsResult {
  bool ok = false;
  std::string message;
  int width = 0;
  int height = 0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  double k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0;
  double rmse_px = 0.0;
};

struct CamFrameRaw {
  double timestamp_s = 0.0;
  int width = 0;
  int height = 0;
  std::vector<uint8_t> gray; // width * height contiguous
};

struct CamImuSyncResult {
  bool ok = false;
  std::string message;
  int valid_pairs = 0;
  int total_pairs = 0;
  double timeshift_cam_imu_s = 0.0; // OpenVINS convention: t_imu = t_cam + td
  double mag_correlation = 0.0;
  std::array<double, 3> axis_correlations{0.0, 0.0, 0.0};
  double omega_rmse_rads = 0.0;
  double angle_from_ortho_deg = 0.0;
  std::array<double, 9> R_ci_rowmajor{1, 0, 0, 0, 1, 0, 0, 0, 1}; // IMU -> Cam
  std::array<double, 9> R_ic_rowmajor{1, 0, 0, 0, 1, 0, 0, 0, 1}; // Cam -> IMU (T_imu_cam)
  std::array<double, 9> R_ci_ortho{1, 0, 0, 0, 1, 0, 0, 0, 1};
};

class OpenVINSCalibrator {
public:
  /// Stage 1: Static IMU gyro bias + Overlapping Allan Deviation noise calibration.
  static StaticImuCalibResult calibrateImuStatic(const std::vector<ImuSampleRaw> &samples,
                                                 double inflate_factor = 5.0);

  /// Stage 2: 6-Position accelerometer bias & scale + joint gyro bias calibration.
  /// face_acc_means ordered [+X, -X, +Y, -Y, +Z, -Z].
  static SixPosImuCalibResult solveImu6Pos(const std::array<std::array<double, 3>, 6> &face_acc_means,
                                           const std::array<std::array<double, 3>, 6> &face_gyr_means,
                                           double gravity_mag = 9.80665);

  /// Stage 3a: Detect checkerboard corners on live grayscale frame and return annotated JPEG.
  static CheckerboardDetectResult detectCheckerboard(const uint8_t *gray_data,
                                                     int width, int height, int bytes_per_row,
                                                     int cols, int rows,
                                                     bool render_preview = true);

  /// Stage 3b: Solve camera intrinsics + distortion (equidistant fisheye for 0.5x Ultra-Wide, radtan for 1x Wide).
  static CameraIntrinsicsResult solveCameraIntrinsics(const std::vector<std::vector<float>> &views_corners_xy,
                                                      int width, int height,
                                                      int cols, int rows,
                                                      double square_size_m,
                                                      bool is_fisheye = false);

  /// Stage 4: Manual Camera-IMU Rotation (R_CI / T_imu_cam) & Unsynchronized Time-Offset (t_d).
  static CamImuSyncResult solveCamImuSyncAndRotation(const std::vector<CamFrameRaw> &frames,
                                                     const std::vector<ImuSampleRaw> &imu_samples,
                                                     const std::array<double, 3> &gyro_bias,
                                                     const std::array<double, 4> &intrinsics_fx_fy_cx_cy,
                                                     const std::array<double, 4> &dist_coeffs_4,
                                                     bool snap_to_ortho = false,
                                                     bool is_fisheye = false);
};

} // namespace ovpro
