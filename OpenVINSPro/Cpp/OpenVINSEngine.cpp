#include "OpenVINSEngine.hpp"

#include <Eigen/Eigen>
#include <opencv2/opencv.hpp>

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;

namespace ovpro {

namespace {

struct ImuCalibParams {
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::Matrix3d accel_matrix = Eigen::Matrix3d::Identity();
};

std::vector<double> parseBracketFloats(const std::string &s) {
  std::vector<double> vals;
  auto l = s.find('[');
  auto r = s.find(']');
  if (l == std::string::npos || r == std::string::npos || r <= l) return vals;
  std::string inner = s.substr(l + 1, r - l - 1);
  for (char &c : inner) {
    if (c == ',') c = ' ';
  }
  std::istringstream iss(inner);
  double v = 0.0;
  while (iss >> v) vals.push_back(v);
  return vals;
}

ImuCalibParams loadImuCalibFile(const std::string &path) {
  ImuCalibParams c;
  std::ifstream f(path);
  if (!f.is_open()) return c;

  std::string line;
  std::string section;
  std::vector<std::vector<double>> mat_rows;

  while (std::getline(f, line)) {
    auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    auto first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) continue;
    std::string trimmed = line.substr(first);

    if (trimmed.rfind("gyro_bias:", 0) == 0) {
      section.clear();
      auto v = parseBracketFloats(trimmed);
      if (v.size() == 3) c.gyro_bias = Eigen::Vector3d(v[0], v[1], v[2]);
    } else if (trimmed.rfind("accel_bias:", 0) == 0) {
      section.clear();
      auto v = parseBracketFloats(trimmed);
      if (v.size() == 3) c.accel_bias = Eigen::Vector3d(v[0], v[1], v[2]);
    } else if (trimmed.rfind("accel_scale:", 0) == 0) {
      section.clear();
      auto v = parseBracketFloats(trimmed);
      if (v.size() == 3) c.accel_matrix = Eigen::Vector3d(v[0], v[1], v[2]).asDiagonal();
    } else if (trimmed.rfind("accel_matrix:", 0) == 0) {
      mat_rows.clear();
      section = "accel_matrix";
    } else if (section == "accel_matrix" && trimmed.rfind("- ", 0) == 0) {
      auto v = parseBracketFloats(trimmed);
      if (v.size() == 3) mat_rows.push_back(v);
    } else if (first == 0 && trimmed.find(':') != std::string::npos) {
      section.clear();
    }
  }
  if (mat_rows.size() == 3) {
    for (int r = 0; r < 3; ++r)
      for (int k = 0; k < 3; ++k) c.accel_matrix(r, k) = mat_rows[r][k];
  }
  return c;
}

struct QueuedFrame {
  double timestamp_s = 0.0;
  double exposure_ms = 0.0;
  cv::Mat gray;
};

} // namespace

struct OpenVINSEngine::Impl {
  std::atomic<bool> running{false};
  std::string last_error;

  ImuCalibParams imu_cal;
  std::shared_ptr<ov_msckf::VioManager> sys;

  mutable std::mutex queue_mtx;
  std::condition_variable queue_cv;
  std::deque<ov_core::ImuData> imu_queue;
  std::deque<QueuedFrame> cam_queue;
  double last_enqueued_imu_ts = -1.0;

  mutable std::mutex state_mtx;
  StateSnapshot snapshot;
  std::vector<PosePoint> traj;
  std::vector<uint8_t> latest_jpg;
  uint64_t latest_jpg_seq = 0;

  std::ofstream traj_file;
  std::ofstream rec_imu_csv;
  std::ofstream rec_cam_csv;
  fs::path rec_cam_dir;

  int jpeg_quality = 75;
  double max_viz_hz = 15.0;

  std::thread worker;

  void workerLoop() {
    auto t_start = std::chrono::steady_clock::now();
    auto t_last_viz = t_start - std::chrono::seconds(1);
    auto t_last_stat = t_start;

    double last_fed_imu_ts = -1.0;
    double last_cam_ts = -1.0;
    double first_pose_ts = -1.0;
    uint64_t imu_count = 0;
    uint64_t vio_frames = 0;
    uint64_t cam_rx_total = 0;
    uint64_t dropped = 0;
    double proc_ms_ema = 0.0;
    double last_exp_ms = 0.0;
    cv::Mat empty_mask;
    std::vector<int> jpg_params = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};

    while (running.load()) {
      std::deque<ov_core::ImuData> local_imu;
      QueuedFrame ready_frame;
      bool has_ready = false;

      {
        std::unique_lock<std::mutex> lk(queue_mtx);
        queue_cv.wait_for(lk, std::chrono::milliseconds(5), [&]() {
          return !running.load() || !imu_queue.empty() || !cam_queue.empty();
        });
        if (!running.load()) break;

        local_imu.swap(imu_queue);
      }

      // 1. Drain IMU packets into OpenVINS strictly in monotonic timestamp order
      for (const auto &m : local_imu) {
        if (m.timestamp <= last_fed_imu_ts) continue;
        sys->feed_measurement_imu(m);
        last_fed_imu_ts = m.timestamp;
        imu_count++;
        if (rec_imu_csv.is_open()) {
          int64_t ns = static_cast<int64_t>(m.timestamp * 1e9);
          rec_imu_csv << ns << "," << std::setprecision(10)
                      << m.wm.x() << "," << m.wm.y() << "," << m.wm.z() << ","
                      << m.am.x() << "," << m.am.y() << "," << m.am.z() << "\n";
        }
      }

      // 2. Pop camera frame ONLY once IMU stream spans past (t_cam + td + 25ms)
      {
        double td_est = sys->get_state()->_calib_dt_CAMtoIMU->value()(0);
        if (!std::isfinite(td_est)) td_est = 0.0;
        td_est = std::clamp(td_est, -0.15, 0.15);
        double lookahead = td_est + 0.025;

        std::lock_guard<std::mutex> lk(queue_mtx);
        while (!cam_queue.empty() && last_fed_imu_ts > cam_queue.front().timestamp_s + lookahead) {
          if (has_ready) dropped++;
          ready_frame = std::move(cam_queue.front());
          cam_queue.pop_front();
          has_ready = true;
          cam_rx_total++;
        }
      }

      auto now = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(now - t_start).count();

      if (has_ready && ready_frame.timestamp_s > last_cam_ts) {
        last_cam_ts = ready_frame.timestamp_s;
        last_exp_ms = ready_frame.exposure_ms;

        if (empty_mask.rows != ready_frame.gray.rows || empty_mask.cols != ready_frame.gray.cols) {
          empty_mask = cv::Mat::zeros(ready_frame.gray.rows, ready_frame.gray.cols, CV_8UC1);
        }

        if (rec_cam_csv.is_open()) {
          int64_t ns = static_cast<int64_t>(ready_frame.timestamp_s * 1e9);
          std::string fname = std::to_string(ns) + ".png";
          cv::imwrite((rec_cam_dir / fname).string(), ready_frame.gray);
          rec_cam_csv << ns << "," << fname << "\n";
        }

        ov_core::CameraData cam_msg;
        cam_msg.timestamp = ready_frame.timestamp_s;
        cam_msg.sensor_ids.push_back(0);
        cam_msg.images.push_back(ready_frame.gray);
        cam_msg.masks.push_back(empty_mask);

        auto t0 = std::chrono::steady_clock::now();
        sys->feed_measurement_camera(cam_msg);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        proc_ms_ema = (vio_frames == 0) ? ms : (0.85 * proc_ms_ema + 0.15 * ms);
        vio_frames++;

        // Extract state & append pose
        auto st = sys->get_state();
        bool init = sys->initialized();
        double td_ms = st->_calib_dt_CAMtoIMU->value()(0) * 1e3;
        Eigen::Vector3d bg = st->_imu->bias_g();
        Eigen::Vector3d ba = st->_imu->bias_a();
        Eigen::Vector3d p = init ? st->_imu->pos() : Eigen::Vector3d::Zero();
        Eigen::Vector3d v = init ? st->_imu->vel() : Eigen::Vector3d::Zero();
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
        if (init) {
          Eigen::Matrix3d R_ItoG = st->_imu->Rot().transpose();
          q = Eigen::Quaterniond(R_ItoG);
          q.normalize();
        }
        auto slam_feats = init ? sys->get_features_SLAM() : std::vector<Eigen::Vector3d>{};

        PosePoint pt;
        bool has_new_pose = false;
        if (init) {
          if (first_pose_ts < 0.0) first_pose_ts = st->_timestamp;
          pt.t_rel = st->_timestamp - first_pose_ts;
          pt.timestamp = st->_timestamp;
          pt.x = p.x(); pt.y = p.y(); pt.z = p.z();
          pt.qx = q.x(); pt.qy = q.y(); pt.qz = q.z(); pt.qw = q.w();
          pt.speed = v.norm();
          has_new_pose = true;

          if (traj_file.is_open()) {
            traj_file << std::fixed << std::setprecision(6) << pt.timestamp << " "
                      << pt.x << " " << pt.y << " " << pt.z << " "
                      << pt.qx << " " << pt.qy << " " << pt.qz << " " << pt.qw << "\n";
            traj_file.flush();
          }
        }

        // Encode viz JPEG throttled to max_viz_hz
        std::vector<uint8_t> encoded_jpg;
        double dt_viz = std::chrono::duration<double>(t1 - t_last_viz).count();
        if (max_viz_hz > 0.0 && dt_viz >= (1.0 / max_viz_hz)) {
          t_last_viz = t1;
          cv::Mat viz = sys->get_historical_viz_image();
          if (viz.empty()) {
            cv::cvtColor(ready_frame.gray, viz, cv::COLOR_GRAY2BGR);
          }
          cv::imencode(".jpg", viz, encoded_jpg, jpg_params);
        }

        {
          std::lock_guard<std::mutex> lk(state_mtx);
          if (has_new_pose) traj.push_back(pt);
          snapshot.running = true;
          snapshot.initialized = init;
          snapshot.elapsed = elapsed;
          snapshot.pos = {p.x(), p.y(), p.z()};
          snapshot.quat = {q.x(), q.y(), q.z(), q.w()};
          snapshot.vel = {v.x(), v.y(), v.z()};
          snapshot.speed = v.norm();
          snapshot.td_ms = td_ms;
          snapshot.slam_count = static_cast<int>(slam_feats.size());
          snapshot.vio_hz = (elapsed > 0.1) ? (vio_frames / elapsed) : 0.0;
          snapshot.proc_ms = proc_ms_ema;
          snapshot.imu_hz = (elapsed > 0.1) ? (imu_count / elapsed) : 0.0;
          snapshot.exp_ms = last_exp_ms;
          snapshot.cam_rx = cam_rx_total;
          snapshot.drop_count = dropped;
          snapshot.pose_count = traj.size();
          snapshot.bg = {bg.x(), bg.y(), bg.z()};
          snapshot.ba = {ba.x(), ba.y(), ba.z()};
          snapshot.slam_pts.clear();
          snapshot.slam_pts.reserve(slam_feats.size());
          for (const auto &f : slam_feats) {
            snapshot.slam_pts.push_back({f.x(), f.y(), f.z()});
          }
          if (!encoded_jpg.empty()) {
            latest_jpg.swap(encoded_jpg);
            latest_jpg_seq++;
          }
        }
      } else {
        // Keep elapsed & IMU Hz fresh while waiting for camera frames
        double dt_st = std::chrono::duration<double>(now - t_last_stat).count();
        if (dt_st >= 0.1) {
          t_last_stat = now;
          std::lock_guard<std::mutex> lk(state_mtx);
          snapshot.running = true;
          snapshot.elapsed = elapsed;
          snapshot.imu_hz = (elapsed > 0.1) ? (imu_count / elapsed) : 0.0;
          snapshot.td_ms = sys->get_state()->_calib_dt_CAMtoIMU->value()(0) * 1e3;
        }
      }
    }

    std::lock_guard<std::mutex> lk(state_mtx);
    snapshot.running = false;
  }
};

OpenVINSEngine::OpenVINSEngine() : impl_(std::make_unique<Impl>()) {}
OpenVINSEngine::~OpenVINSEngine() { stop(); }

bool OpenVINSEngine::start(const std::string &estimator_config_path,
                           const std::string &imu_calib_path,
                           const std::string &traj_output_path,
                           const std::string &euroc_record_dir,
                           int jpeg_quality,
                           double max_viz_hz) {
  stop();
  impl_->last_error.clear();

  try {
    impl_->imu_cal = loadImuCalibFile(imu_calib_path);
    impl_->jpeg_quality = std::clamp(jpeg_quality, 30, 95);
    impl_->max_viz_hz = max_viz_hz;

    auto parser = std::make_shared<ov_core::YamlParser>(estimator_config_path);
    ov_core::Printer::setPrintLevel("WARNING");
    ov_msckf::VioManagerOptions params;
    params.print_and_load(parser);
    params.use_multi_threading_pubs = false;
    params.use_multi_threading_subs = false;
    impl_->sys = std::make_shared<ov_msckf::VioManager>(params);

    if (!traj_output_path.empty()) {
      std::error_code ec;
      fs::create_directories(fs::path(traj_output_path).parent_path(), ec);
      impl_->traj_file.open(traj_output_path, std::ios::out | std::ios::trunc);
      if (impl_->traj_file.is_open()) {
        impl_->traj_file << "# timestamp tx ty tz qx qy qz qw\n";
      }
    }

    if (!euroc_record_dir.empty()) {
      std::error_code ec;
      fs::create_directories(fs::path(euroc_record_dir) / "mav0/imu0", ec);
      impl_->rec_cam_dir = fs::path(euroc_record_dir) / "mav0/cam0/data";
      fs::create_directories(impl_->rec_cam_dir, ec);
      impl_->rec_imu_csv.open(fs::path(euroc_record_dir) / "mav0/imu0/data.csv");
      impl_->rec_imu_csv << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                            "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
      impl_->rec_cam_csv.open(fs::path(euroc_record_dir) / "mav0/cam0/data.csv");
      impl_->rec_cam_csv << "#timestamp [ns],filename\n";
    }

    {
      std::lock_guard<std::mutex> lk(impl_->queue_mtx);
      impl_->imu_queue.clear();
      impl_->cam_queue.clear();
      impl_->last_enqueued_imu_ts = -1.0;
    }
    {
      std::lock_guard<std::mutex> lk(impl_->state_mtx);
      impl_->traj.clear();
      impl_->latest_jpg.clear();
      impl_->snapshot = StateSnapshot{};
      impl_->snapshot.running = true;
      impl_->snapshot.td_ms = params.calib_camimu_dt * 1e3;
    }

    impl_->running.store(true);
    impl_->worker = std::thread([this]() { impl_->workerLoop(); });
    return true;
  } catch (const std::exception &e) {
    impl_->last_error = e.what();
    stop();
    return false;
  }
}

void OpenVINSEngine::stop() {
  impl_->running.store(false);
  impl_->queue_cv.notify_all();
  if (impl_->worker.joinable()) {
    impl_->worker.join();
  }
  if (impl_->traj_file.is_open()) impl_->traj_file.close();
  if (impl_->rec_imu_csv.is_open()) impl_->rec_imu_csv.close();
  if (impl_->rec_cam_csv.is_open()) impl_->rec_cam_csv.close();
  impl_->sys.reset();
}

bool OpenVINSEngine::isRunning() const { return impl_->running.load(); }

void OpenVINSEngine::feedImu(double timestamp_s,
                             double ax, double ay, double az,
                             double gx, double gy, double gz) {
  if (!impl_->running.load()) return;

  Eigen::Vector3d a_raw(ax, ay, az);
  Eigen::Vector3d w_raw(gx, gy, gz);
  Eigen::Vector3d a_cal = impl_->imu_cal.accel_matrix * (a_raw - impl_->imu_cal.accel_bias);
  Eigen::Vector3d w_cal = w_raw - impl_->imu_cal.gyro_bias;

  ov_core::ImuData msg;
  msg.timestamp = timestamp_s;
  msg.am = a_cal;
  msg.wm = w_cal;

  {
    std::lock_guard<std::mutex> lk(impl_->queue_mtx);
    if (timestamp_s <= impl_->last_enqueued_imu_ts) return;
    impl_->last_enqueued_imu_ts = timestamp_s;
    if (impl_->imu_queue.size() > 2000) impl_->imu_queue.pop_front();
    impl_->imu_queue.push_back(msg);
  }
  impl_->queue_cv.notify_one();
}

void OpenVINSEngine::feedCamera(double timestamp_s,
                                double exposure_ms,
                                const uint8_t *gray_data,
                                int width,
                                int height,
                                int bytes_per_row) {
  if (!impl_->running.load() || !gray_data || width <= 0 || height <= 0) return;

  cv::Mat gray(height, width, CV_8UC1);
  if (bytes_per_row == width) {
    std::memcpy(gray.data, gray_data, static_cast<size_t>(width) * static_cast<size_t>(height));
  } else {
    for (int r = 0; r < height; ++r) {
      std::memcpy(gray.ptr<uint8_t>(r), gray_data + static_cast<size_t>(r) * static_cast<size_t>(bytes_per_row),
                  static_cast<size_t>(width));
    }
  }

  QueuedFrame qf;
  qf.timestamp_s = timestamp_s;
  qf.exposure_ms = exposure_ms;
  qf.gray = std::move(gray);

  {
    std::lock_guard<std::mutex> lk(impl_->queue_mtx);
    if (impl_->cam_queue.size() >= 6) impl_->cam_queue.pop_front();
    impl_->cam_queue.push_back(std::move(qf));
  }
  impl_->queue_cv.notify_one();
}

StateSnapshot OpenVINSEngine::getSnapshot() const {
  std::lock_guard<std::mutex> lk(impl_->state_mtx);
  return impl_->snapshot;
}

std::vector<PosePoint> OpenVINSEngine::getTrajectorySince(size_t since_index, size_t &out_total) const {
  std::lock_guard<std::mutex> lk(impl_->state_mtx);
  out_total = impl_->traj.size();
  if (since_index >= impl_->traj.size()) return {};
  return std::vector<PosePoint>(impl_->traj.begin() + static_cast<ptrdiff_t>(since_index), impl_->traj.end());
}

bool OpenVINSEngine::getLatestVizJpeg(std::vector<uint8_t> &out_jpeg, uint64_t &out_seq) const {
  std::lock_guard<std::mutex> lk(impl_->state_mtx);
  if (impl_->latest_jpg.empty()) return false;
  out_jpeg = impl_->latest_jpg;
  out_seq = impl_->latest_jpg_seq;
  return true;
}

std::string OpenVINSEngine::lastError() const { return impl_->last_error; }

} // namespace ovpro
