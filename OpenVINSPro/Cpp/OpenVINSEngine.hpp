#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ovpro {

struct PosePoint {
  double t_rel = 0.0;
  double timestamp = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
  double speed = 0.0;
};

struct StateSnapshot {
  bool running = false;
  bool initialized = false;
  double elapsed = 0.0;
  std::array<double, 3> pos{0.0, 0.0, 0.0};
  std::array<double, 4> quat{0.0, 0.0, 0.0, 1.0}; // Hamilton R_ItoG [qx, qy, qz, qw]
  std::array<double, 3> vel{0.0, 0.0, 0.0};
  double speed = 0.0;
  double td_ms = 0.0;
  int slam_count = 0;
  double vio_hz = 0.0;
  double proc_ms = 0.0;
  double imu_hz = 0.0;
  double exp_ms = 0.0;
  uint64_t cam_rx = 0;
  uint64_t drop_count = 0;
  uint64_t pose_count = 0;
  std::array<double, 3> bg{0.0, 0.0, 0.0};
  std::array<double, 3> ba{0.0, 0.0, 0.0};
  std::vector<std::array<double, 3>> slam_pts;
};

class OpenVINSEngine {
public:
  OpenVINSEngine();
  ~OpenVINSEngine();

  OpenVINSEngine(const OpenVINSEngine &) = delete;
  OpenVINSEngine &operator=(const OpenVINSEngine &) = delete;

  /// Initialize OpenVINS with estimator_config.yaml, runtime imu_calib.yaml, and optional output paths.
  bool start(const std::string &estimator_config_path,
             const std::string &imu_calib_path,
             const std::string &traj_output_path,
             const std::string &euroc_record_dir = "",
             int jpeg_quality = 75,
             double max_viz_hz = 15.0);

  void stop();
  bool isRunning() const;

  /// Feed raw IMU sample (specific force in m/s^2, angular rate in rad/s, uptime timestamp in seconds).
  /// Runtime calibration (gyro_bias, accel_bias, accel_scale) is applied internally.
  void feedImu(double timestamp_s,
               double ax, double ay, double az,
               double gx, double gy, double gz);

  /// Feed grayscale 8-bit image frame (Y plane from AVCaptureVideoDataOutput).
  /// Copies buffer quickly so caller can unlock CVPixelBuffer immediately.
  void feedCamera(double timestamp_s,
                  double exposure_ms,
                  const uint8_t *gray_data,
                  int width,
                  int height,
                  int bytes_per_row);

  StateSnapshot getSnapshot() const;

  /// Fetch newly appended trajectory poses since `since_index`.
  std::vector<PosePoint> getTrajectorySince(size_t since_index, size_t &out_total) const;

  /// Copy latest visualization JPEG (OpenVINS historical KLT/SLAM tracks overlay).
  bool getLatestVizJpeg(std::vector<uint8_t> &out_jpeg, uint64_t &out_seq) const;

  /// Last startup/runtime error message if start() returned false.
  std::string lastError() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace ovpro
