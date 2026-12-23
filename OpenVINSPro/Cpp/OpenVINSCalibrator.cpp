#include "OpenVINSCalibrator.hpp"

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>

namespace ovpro {

namespace {

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

void computeOADEV(const std::vector<double> &x, double fs,
                  std::vector<double> &taus, std::vector<double> &adevs) {
  taus.clear();
  adevs.clear();
  const size_t n = x.size();
  if (n < 20 || fs <= 0.0) return;

  const double dt = 1.0 / fs;
  std::vector<double> theta(n + 1, 0.0);
  for (size_t i = 0; i < n; ++i) {
    theta[i + 1] = theta[i] + x[i] * dt;
  }

  const size_t max_m = std::max<size_t>(2, n / 4);
  std::vector<size_t> ms;
  const int num_pts = 50;
  for (int i = 0; i < num_pts; ++i) {
    double expv = (static_cast<double>(i) / (num_pts - 1)) * std::log10(static_cast<double>(max_m));
    size_t m = std::max<size_t>(1, static_cast<size_t>(std::floor(std::pow(10.0, expv))));
    if (ms.empty() || ms.back() != m) ms.push_back(m);
  }

  for (size_t m : ms) {
    if (2 * m >= n) continue;
    const double tau = static_cast<double>(m) * dt;
    double sum_sq = 0.0;
    const size_t cnt = n - 2 * m;
    for (size_t k = 0; k < cnt; ++k) {
      double d2 = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
      sum_sq += d2 * d2;
    }
    double avar = 0.5 * (sum_sq / static_cast<double>(cnt)) / (tau * tau);
    taus.push_back(tau);
    adevs.push_back(std::sqrt(std::max(avar, 0.0)));
  }
}

double medianOf(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  size_t m = v.size() / 2;
  return (v.size() % 2 == 1) ? v[m] : 0.5 * (v[m - 1] + v[m]);
}

bool estimatePureRotationRANSAC(const std::vector<Eigen::Vector3d> &p0,
                                const std::vector<Eigen::Vector3d> &p1,
                                Eigen::Matrix3d &R_out,
                                double &inlier_ratio,
                                int &inlier_count) {
  const int n = static_cast<int>(p0.size());
  if (n < 12) return false;

  std::mt19937 rng(42);
  std::uniform_int_distribution<int> dist(0, n - 1);
  const double cos_thresh = std::cos(0.008); // ~0.46 deg

  std::vector<uint8_t> best_mask(n, 0);
  int best_cnt = 0;

  for (int iter = 0; iter < 80; ++iter) {
    int i0 = dist(rng), i1 = dist(rng), i2 = dist(rng);
    if (i0 == i1 || i1 == i2 || i0 == i2) continue;

    Eigen::Matrix3d H = p0[i0] * p1[i0].transpose() +
                        p0[i1] * p1[i1].transpose() +
                        p0[i2] * p1[i2].transpose();
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R = svd.matrixV() * svd.matrixU().transpose();
    if (R.determinant() < 0.0) {
      Eigen::Matrix3d V = svd.matrixV();
      V.col(2) *= -1.0;
      R = V * svd.matrixU().transpose();
    }

    int cnt = 0;
    std::vector<uint8_t> mask(n, 0);
    for (int k = 0; k < n; ++k) {
      double dot = (R * p0[k]).dot(p1[k]);
      if (dot > cos_thresh) {
        mask[k] = 1;
        cnt++;
      }
    }
    if (cnt > best_cnt) {
      best_cnt = cnt;
      best_mask.swap(mask);
    }
  }

  if (best_cnt < 10) return false;

  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (int k = 0; k < n; ++k) {
    if (best_mask[k]) H += p0[k] * p1[k].transpose();
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  R_out = svd.matrixV() * svd.matrixU().transpose();
  if (R_out.determinant() < 0.0) {
    Eigen::Matrix3d V = svd.matrixV();
    V.col(2) *= -1.0;
    R_out = V * svd.matrixU().transpose();
  }
  inlier_count = best_cnt;
  inlier_ratio = static_cast<double>(best_cnt) / static_cast<double>(n);
  return true;
}

double interpLinear(const std::vector<double> &ts, const std::vector<double> &ys, double t) {
  if (ts.empty()) return 0.0;
  if (t <= ts.front()) return ys.front();
  if (t >= ts.back()) return ys.back();
  auto it = std::lower_bound(ts.begin(), ts.end(), t);
  size_t i1 = static_cast<size_t>(it - ts.begin());
  if (i1 == 0) return ys[0];
  size_t i0 = i1 - 1;
  double denom = std::max(ts[i1] - ts[i0], 1e-9);
  double alpha = (t - ts[i0]) / denom;
  return ys[i0] + alpha * (ys[i1] - ys[i0]);
}

double pearsonCorr(const std::vector<double> &a, const std::vector<double> &b) {
  const size_t n = a.size();
  if (n < 3 || b.size() != n) return 0.0;
  double ma = std::accumulate(a.begin(), a.end(), 0.0) / n;
  double mb = std::accumulate(b.begin(), b.end(), 0.0) / n;
  double num = 0.0, da = 0.0, db = 0.0;
  for (size_t i = 0; i < n; ++i) {
    double xa = a[i] - ma, xb = b[i] - mb;
    num += xa * xb;
    da += xa * xa;
    db += xb * xb;
  }
  double den = std::sqrt(da * db);
  return (den > 1e-12) ? (num / den) : 0.0;
}

Eigen::Matrix3d nearestOrtho90(const Eigen::Matrix3d &R) {
  Eigen::Matrix3d best = Eigen::Matrix3d::Identity();
  double best_tr = -1e9;
  int perm[3] = {0, 1, 2};
  do {
    for (int s0 : {-1, 1}) {
      for (int s1 : {-1, 1}) {
        for (int s2 : {-1, 1}) {
          Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
          M(0, perm[0]) = s0;
          M(1, perm[1]) = s1;
          M(2, perm[2]) = s2;
          if (M.determinant() > 0.5) {
            double tr = (M.transpose() * R).trace();
            if (tr > best_tr) {
              best_tr = tr;
              best = M;
            }
          }
        }
      }
    }
  } while (std::next_permutation(perm, perm + 3));
  return best;
}

} // namespace

StaticImuCalibResult OpenVINSCalibrator::calibrateImuStatic(const std::vector<ImuSampleRaw> &samples,
                                                            double inflate_factor) {
  StaticImuCalibResult res;
  const size_t n = samples.size();
  if (n < 200) {
    res.message = "样本数量不足（至少需要 200 帧静止数据）";
    return res;
  }

  double dt_sum = 0.0;
  int dt_cnt = 0;
  for (size_t i = 1; i < n; ++i) {
    double dt = samples[i].timestamp_s - samples[i - 1].timestamp_s;
    if (dt > 1e-4 && dt < 0.2) {
      dt_sum += dt;
      dt_cnt++;
    }
  }
  const double fs = (dt_cnt > 0) ? (dt_cnt / dt_sum) : 100.0;
  res.eff_rate_hz = fs;
  res.duration_s = static_cast<double>(n) / fs;

  std::array<std::vector<double>, 3> acc, gyr;
  for (int a = 0; a < 3; ++a) {
    acc[a].reserve(n);
    gyr[a].reserve(n);
  }

  Eigen::Vector3d a_sum = Eigen::Vector3d::Zero();
  Eigen::Vector3d g_sum = Eigen::Vector3d::Zero();
  for (const auto &s : samples) {
    acc[0].push_back(s.ax); acc[1].push_back(s.ay); acc[2].push_back(s.az);
    gyr[0].push_back(s.gx); gyr[1].push_back(s.gy); gyr[2].push_back(s.gz);
    a_sum += Eigen::Vector3d(s.ax, s.ay, s.az);
    g_sum += Eigen::Vector3d(s.gx, s.gy, s.gz);
  }
  Eigen::Vector3d a_mean = a_sum / static_cast<double>(n);
  Eigen::Vector3d g_mean = g_sum / static_cast<double>(n);
  res.accel_mean = {a_mean.x(), a_mean.y(), a_mean.z()};
  res.gyro_bias = {g_mean.x(), g_mean.y(), g_mean.z()};

  // Motion check in 2-second blocks
  const size_t blk = std::max<size_t>(50, static_cast<size_t>(fs * 2.0));
  for (size_t off = 0; off + blk <= n; off += blk) {
    double g_var = 0.0, a_var = 0.0;
    for (int ax = 0; ax < 3; ++ax) {
      double mg = 0.0, ma = 0.0;
      for (size_t i = off; i < off + blk; ++i) {
        mg += gyr[ax][i];
        ma += acc[ax][i];
      }
      mg /= blk; ma /= blk;
      for (size_t i = off; i < off + blk; ++i) {
        g_var += (gyr[ax][i] - mg) * (gyr[ax][i] - mg);
        a_var += (acc[ax][i] - ma) * (acc[ax][i] - ma);
      }
    }
    if (std::sqrt(g_var / blk) > 0.035 || std::sqrt(a_var / blk) > 0.28) {
      res.motion_warnings++;
    }
  }

  auto estimateNoise = [&](const std::array<std::vector<double>, 3> &series, bool is_gyro,
                           double &wn_max, double &rw_max) {
    wn_max = 0.0;
    rw_max = 0.0;
    for (int ax = 0; ax < 3; ++ax) {
      std::vector<double> taus, adevs;
      computeOADEV(series[ax], fs, taus, adevs);

      std::vector<double> short_wn;
      for (size_t i = 0; i < taus.size(); ++i) {
        if (taus[i] >= std::max(2.0 / fs, 0.02) && taus[i] <= std::min(0.6, res.duration_s / 8.0)) {
          short_wn.push_back(adevs[i] * std::sqrt(taus[i]));
        }
      }
      double wn = 0.0;
      if (!short_wn.empty()) {
        wn = medianOf(short_wn);
      } else {
        double mean = std::accumulate(series[ax].begin(), series[ax].end(), 0.0) / n;
        double sq = 0.0;
        for (double v : series[ax]) sq += (v - mean) * (v - mean);
        wn = std::sqrt(sq / std::max<size_t>(1, n - 1)) / std::sqrt(fs);
      }

      double rw = is_gyro ? 2.0e-5 : 3.0e-4;
      if (!taus.empty()) {
        auto min_it = std::min_element(adevs.begin(), adevs.end());
        size_t min_idx = static_cast<size_t>(min_it - adevs.begin());
        if (res.duration_s >= 1800.0 && min_idx + 3 < taus.size()) {
          std::vector<double> rws;
          for (size_t i = min_idx + 1; i < taus.size(); ++i) {
            rws.push_back(adevs[i] * std::sqrt(3.0 / taus[i]));
          }
          rw = medianOf(rws);
        } else {
          double emp = adevs.back() * std::sqrt(3.0 / std::max(taus.back(), 1.0));
          rw = is_gyro ? std::clamp(emp, 2.0e-5, 5.0e-4) : std::clamp(emp, 3.0e-4, 5.0e-3);
        }
      }
      wn_max = std::max(wn_max, wn);
      rw_max = std::max(rw_max, rw);
    }
  };

  estimateNoise(gyr, true, res.gyro_noise_raw, res.gyro_rw_raw);
  estimateNoise(acc, false, res.accel_noise_raw, res.accel_rw_raw);

  // Inflate for OpenVINS unsynchronized rolling-shutter robustness with safe floors
  res.gyro_noise_ov = std::max(res.gyro_noise_raw * inflate_factor, 1.5e-3);
  res.gyro_rw_ov = std::max(res.gyro_rw_raw * inflate_factor, 1.0e-4);
  res.accel_noise_ov = std::max(res.accel_noise_raw * inflate_factor, 1.5e-2);
  res.accel_rw_ov = std::max(res.accel_rw_raw * inflate_factor, 1.5e-3);

  res.ok = true;
  res.message = (res.motion_warnings > 0)
                    ? "标定完成（检测到轻微晃动，建议静置重测以获更高精度）"
                    : "静态 IMU 标定完成";
  return res;
}

SixPosImuCalibResult OpenVINSCalibrator::solveImu6Pos(
    const std::array<std::array<double, 3>, 6> &face_acc_means,
    const std::array<std::array<double, 3>, 6> &face_gyr_means,
    double gravity_mag) {
  SixPosImuCalibResult res;

  Eigen::Matrix<double, 6, 3> A;
  for (int k = 0; k < 6; ++k) {
    A(k, 0) = face_acc_means[k][0];
    A(k, 1) = face_acc_means[k][1];
    A(k, 2) = face_acc_means[k][2];
    res.raw_norms[k] = A.row(k).norm();
  }

  Eigen::Vector3d bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d scale = Eigen::Vector3d::Ones();
  // Faces ordered: 0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z
  for (int ax = 0; ax < 3; ++ax) {
    double a_pos = A(ax * 2, ax);
    double a_neg = A(ax * 2 + 1, ax);
    if (a_pos - a_neg < 10.0) {
      res.message = "6 面数据轴向区分度不足，请确保 6 个正反面均正确采集";
      return res;
    }
    bias(ax) = 0.5 * (a_pos + a_neg);
    scale(ax) = (2.0 * gravity_mag) / (a_pos - a_neg);
  }

  // Gauss-Newton refinement minimizing sum_k (||diag(s)*(a_k - b)|| - g)^2
  Eigen::Matrix<double, 6, 1> p;
  p.head<3>() = bias;
  p.tail<3>() = scale;

  for (int it = 0; it < 30; ++it) {
    Eigen::Vector3d b = p.head<3>();
    Eigen::Vector3d s = p.tail<3>();
    Eigen::Matrix<double, 6, 1> r;
    Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Zero();
    for (int k = 0; k < 6; ++k) {
      Eigen::Vector3d diff = A.row(k).transpose() - b;
      Eigen::Vector3d cal = diff.cwiseProduct(s);
      double nm = std::max(cal.norm(), 1e-9);
      r(k) = nm - gravity_mag;
      for (int j = 0; j < 3; ++j) {
        J(k, j) = -cal(j) * s(j) / nm;
        J(k, 3 + j) = cal(j) * diff(j) / nm;
      }
    }
    Eigen::Matrix<double, 6, 1> dp = J.colPivHouseholderQr().solve(-r);
    p += dp;
    if (dp.norm() < 1e-10) break;
  }

  bias = p.head<3>();
  scale = p.tail<3>();

  Eigen::Vector3d g_bias = Eigen::Vector3d::Zero();
  for (int k = 0; k < 6; ++k) {
    g_bias += Eigen::Vector3d(face_gyr_means[k][0], face_gyr_means[k][1], face_gyr_means[k][2]);
    Eigen::Vector3d cal = (A.row(k).transpose() - bias).cwiseProduct(scale);
    res.cal_norms[k] = cal.norm();
  }
  g_bias /= 6.0;

  res.accel_bias = {bias.x(), bias.y(), bias.z()};
  res.accel_scale = {scale.x(), scale.y(), scale.z()};
  res.gyro_bias = {g_bias.x(), g_bias.y(), g_bias.z()};
  res.ok = true;
  res.message = "6 面加速度计 + 陀螺联合标定成功";
  return res;
}

CheckerboardDetectResult OpenVINSCalibrator::detectCheckerboard(const uint8_t *gray_data,
                                                                int width, int height, int bytes_per_row,
                                                                int cols, int rows,
                                                                bool render_preview) {
  CheckerboardDetectResult out;
  if (!gray_data || width <= 0 || height <= 0 || cols < 3 || rows < 3) return out;

  cv::Mat gray(height, width, CV_8UC1, const_cast<uint8_t *>(gray_data), static_cast<size_t>(bytes_per_row));
  cv::Mat gray_contig = gray.isContinuous() ? gray : gray.clone();

  cv::Size pattern(cols, rows);
  std::vector<cv::Point2f> corners;
  bool found = cv::findChessboardCorners(
      gray_contig, pattern, corners,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);

  if (found) {
    cv::cornerSubPix(gray_contig, corners, cv::Size(7, 7), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
    out.found = true;
    out.corners_xy.reserve(corners.size() * 2);
    double cx = 0.0, cy = 0.0;
    for (const auto &pt : corners) {
      out.corners_xy.push_back(pt.x);
      out.corners_xy.push_back(pt.y);
      cx += pt.x;
      cy += pt.y;
    }
    out.center_x = static_cast<float>(cx / corners.size());
    out.center_y = static_cast<float>(cy / corners.size());
  }

  if (render_preview) {
    cv::Mat bgr;
    cv::cvtColor(gray_contig, bgr, cv::COLOR_GRAY2BGR);
    if (found) {
      cv::drawChessboardCorners(bgr, pattern, corners, true);
    }
    cv::imencode(".jpg", bgr, out.preview_jpeg, {cv::IMWRITE_JPEG_QUALITY, 75});
  }
  return out;
}

CameraIntrinsicsResult OpenVINSCalibrator::solveCameraIntrinsics(
    const std::vector<std::vector<float>> &views_corners_xy,
    int width, int height,
    int cols, int rows,
    double square_size_m,
    bool is_fisheye) {
  CameraIntrinsicsResult res;
  res.width = width;
  res.height = height;
  if (views_corners_xy.size() < 8) {
    res.message = "有效棋盘格视角不足（建议采集 15–25 张不同角度画面）";
    return res;
  }

  std::vector<cv::Point3f> objp;
  objp.reserve(static_cast<size_t>(cols * rows));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      objp.emplace_back(static_cast<float>(c * square_size_m), static_cast<float>(r * square_size_m), 0.0f);
    }
  }

  std::vector<std::vector<cv::Point3f>> objpoints;
  std::vector<std::vector<cv::Point2f>> imgpoints;
  const size_t expected_floats = static_cast<size_t>(cols * rows * 2);
  for (const auto &v : views_corners_xy) {
    if (v.size() != expected_floats) continue;
    std::vector<cv::Point2f> pts;
    pts.reserve(static_cast<size_t>(cols * rows));
    for (size_t i = 0; i < expected_floats; i += 2) {
      pts.emplace_back(v[i], v[i + 1]);
    }
    objpoints.push_back(objp);
    imgpoints.push_back(std::move(pts));
  }
  if (imgpoints.size() < 8) {
    res.message = "角点格式不完整，无法解算内参";
    return res;
  }

  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  double rmse = 1e9;
  if (is_fisheye) {
    // Kannala-Brandt equidistant model (OpenVINS CamEqui): ideal for 120 deg 0.5x Ultra-Wide
    std::vector<std::vector<cv::Point3d>> obj_d;
    std::vector<std::vector<cv::Point2d>> img_d;
    obj_d.reserve(objpoints.size());
    img_d.reserve(imgpoints.size());
    for (size_t i = 0; i < objpoints.size(); ++i) {
      std::vector<cv::Point3d> o; o.reserve(objpoints[i].size());
      std::vector<cv::Point2d> p; p.reserve(imgpoints[i].size());
      for (const auto &pt : objpoints[i]) o.emplace_back(pt.x, pt.y, pt.z);
      for (const auto &pt : imgpoints[i]) p.emplace_back(pt.x, pt.y);
      obj_d.push_back(std::move(o));
      img_d.push_back(std::move(p));
    }
    cv::Mat D = cv::Mat::zeros(4, 1, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;
    cv::TermCriteria tc(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 50, 1e-6);
    try {
      int flags = cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_CHECK_COND | cv::fisheye::CALIB_FIX_SKEW;
      rmse = cv::fisheye::calibrate(obj_d, img_d, cv::Size(width, height), K, D, rvecs, tvecs, flags, tc);
    } catch (const cv::Exception &) {
      K = cv::Mat::eye(3, 3, CV_64F);
      D = cv::Mat::zeros(4, 1, CV_64F);
      rvecs.clear();
      tvecs.clear();
      try {
        int flags = cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_FIX_SKEW;
        rmse = cv::fisheye::calibrate(obj_d, img_d, cv::Size(width, height), K, D, rvecs, tvecs, flags, tc);
      } catch (const cv::Exception &e) {
        res.message = std::string("鱼眼标定失败，请确保棋盘格静止清晰并覆盖四角: ") + e.what();
        return res;
      }
    }
    res.fx = K.at<double>(0, 0);
    res.fy = K.at<double>(1, 1);
    res.cx = K.at<double>(0, 2);
    res.cy = K.at<double>(1, 2);
    res.k1 = D.at<double>(0, 0);
    res.k2 = D.at<double>(1, 0);
    res.p1 = D.at<double>(2, 0); // k3 in equidistant
    res.p2 = D.at<double>(3, 0); // k4 in equidistant
  } else {
    cv::Mat dist = cv::Mat::zeros(5, 1, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;
    rmse = cv::calibrateCamera(objpoints, imgpoints, cv::Size(width, height),
                               K, dist, rvecs, tvecs, cv::CALIB_FIX_K3);
    res.fx = K.at<double>(0, 0);
    res.fy = K.at<double>(1, 1);
    res.cx = K.at<double>(0, 2);
    res.cy = K.at<double>(1, 2);
    res.k1 = dist.at<double>(0, 0);
    res.k2 = dist.at<double>(1, 0);
    res.p1 = dist.at<double>(2, 0);
    res.p2 = dist.at<double>(3, 0);
  }
  res.rmse_px = rmse;
  res.ok = std::isfinite(rmse) && res.fx > 50.0 && res.fy > 50.0;
  res.message = res.ok
                    ? (is_fisheye ? "相机内参 + equidistant 广角鱼眼畸变标定成功" : "相机内参 + radtan 畸变标定成功")
                    : "标定发散，请检查棋盘格静止清晰并覆盖画面四角";
  return res;
}

CamImuSyncResult OpenVINSCalibrator::solveCamImuSyncAndRotation(
    const std::vector<CamFrameRaw> &frames,
    const std::vector<ImuSampleRaw> &imu_samples,
    const std::array<double, 3> &gyro_bias,
    const std::array<double, 4> &intrinsics_fx_fy_cx_cy,
    const std::array<double, 4> &dist_coeffs_4,
    bool snap_to_ortho,
    bool is_fisheye) {
  CamImuSyncResult res;
  if (frames.size() < 25 || imu_samples.size() < 150) {
    res.message = "相机帧或 IMU 样本不足，请完整旋转 12–16 秒";
    return res;
  }

  cv::Mat K = (cv::Mat_<double>(3, 3) <<
      intrinsics_fx_fy_cx_cy[0], 0.0, intrinsics_fx_fy_cx_cy[2],
      0.0, intrinsics_fx_fy_cx_cy[1], intrinsics_fx_fy_cx_cy[3],
      0.0, 0.0, 1.0);
  cv::Mat D = (cv::Mat_<double>(4, 1) <<
      dist_coeffs_4[0], dist_coeffs_4[1], dist_coeffs_4[2], dist_coeffs_4[3]);

  std::vector<double> cam_t;
  std::vector<Eigen::Vector3d> cam_w;
  res.total_pairs = static_cast<int>(frames.size()) - 1;

  for (size_t i = 0; i + 1 < frames.size(); ++i) {
    const auto &f0 = frames[i];
    const auto &f1 = frames[i + 1];
    double dt = f1.timestamp_s - f0.timestamp_s;
    if (dt <= 0.005 || dt > 0.25) continue;
    if (f0.width != f1.width || f0.height != f1.height) continue;

    cv::Mat img0(f0.height, f0.width, CV_8UC1, const_cast<uint8_t *>(f0.gray.data()));
    cv::Mat img1(f1.height, f1.width, CV_8UC1, const_cast<uint8_t *>(f1.gray.data()));

    std::vector<cv::Point2f> pts0;
    cv::goodFeaturesToTrack(img0, pts0, 160, 0.01, 12.0);
    if (pts0.size() < 20) continue;

    std::vector<cv::Point2f> pts1, pts0_back;
    std::vector<uchar> st1, st2;
    std::vector<float> err1, err2;
    cv::calcOpticalFlowPyrLK(img0, img1, pts0, pts1, st1, err1, cv::Size(15, 15), 3);
    cv::calcOpticalFlowPyrLK(img1, img0, pts1, pts0_back, st2, err2, cv::Size(15, 15), 3);

    std::vector<cv::Point2f> v0, v1;
    for (size_t k = 0; k < pts0.size(); ++k) {
      if (st1[k] && st2[k]) {
        double fb = cv::norm(pts0[k] - pts0_back[k]);
        if (fb < 1.0) {
          v0.push_back(pts0[k]);
          v1.push_back(pts1[k]);
        }
      }
    }
    if (v0.size() < 15) continue;

    std::vector<cv::Point2f> u0, u1;
    if (is_fisheye) {
      cv::fisheye::undistortPoints(v0, u0, K, D);
      cv::fisheye::undistortPoints(v1, u1, K, D);
    } else {
      cv::undistortPoints(v0, u0, K, D);
      cv::undistortPoints(v1, u1, K, D);
    }

    std::vector<Eigen::Vector3d> p0, p1;
    p0.reserve(u0.size());
    p1.reserve(u1.size());
    for (size_t k = 0; k < u0.size(); ++k) {
      p0.push_back(Eigen::Vector3d(u0[k].x, u0[k].y, 1.0).normalized());
      p1.push_back(Eigen::Vector3d(u1[k].x, u1[k].y, 1.0).normalized());
    }

    Eigen::Matrix3d dR;
    double ratio = 0.0;
    int inliers = 0;
    if (!estimatePureRotationRANSAC(p0, p1, dR, ratio, inliers) || ratio < 0.55 || inliers < 12) {
      continue;
    }

    cv::Mat dR_cv(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) dR_cv.at<double>(r, c) = dR(r, c);
    cv::Mat rvec;
    cv::Rodrigues(dR_cv, rvec);
    Eigen::Vector3d wc(-rvec.at<double>(0) / dt, -rvec.at<double>(1) / dt, -rvec.at<double>(2) / dt);
    if (wc.norm() > 10.0) continue;

    cam_t.push_back(0.5 * (f0.timestamp_s + f1.timestamp_s));
    cam_w.push_back(wc);
  }

  res.valid_pairs = static_cast<int>(cam_t.size());
  if (res.valid_pairs < 25) {
    res.message = "有效光流旋转帧对不足（请对准光线充足、纹理丰富的场景平稳旋转）";
    return res;
  }

  // Prepare lightly smoothed bias-corrected IMU gyro stream
  const size_t ni = imu_samples.size();
  std::vector<double> imu_ts(ni), imu_mag(ni);
  std::array<std::vector<double>, 3> imu_g;
  for (int a = 0; a < 3; ++a) imu_g[a].resize(ni);
  for (size_t i = 0; i < ni; ++i) {
    imu_ts[i] = imu_samples[i].timestamp_s;
    double gx = imu_samples[i].gx - gyro_bias[0];
    double gy = imu_samples[i].gy - gyro_bias[1];
    double gz = imu_samples[i].gz - gyro_bias[2];
    imu_g[0][i] = gx; imu_g[1][i] = gy; imu_g[2][i] = gz;
    imu_mag[i] = std::sqrt(gx * gx + gy * gy + gz * gz);
  }

  auto boxSmooth = [](const std::vector<double> &in, int half_w) {
    std::vector<double> out(in.size(), 0.0);
    for (size_t i = 0; i < in.size(); ++i) {
      size_t lo = (i > static_cast<size_t>(half_w)) ? (i - half_w) : 0;
      size_t hi = std::min(in.size() - 1, i + half_w);
      double s = 0.0;
      for (size_t j = lo; j <= hi; ++j) s += in[j];
      out[i] = s / static_cast<double>(hi - lo + 1);
    }
    return out;
  };

  std::vector<double> imu_mag_s = boxSmooth(imu_mag, 2);
  std::array<std::vector<double>, 3> imu_g_s = {
      boxSmooth(imu_g[0], 2), boxSmooth(imu_g[1], 2), boxSmooth(imu_g[2], 2)};

  std::vector<double> cam_mag(cam_w.size());
  for (size_t i = 0; i < cam_w.size(); ++i) cam_mag[i] = cam_w[i].norm();

  // 1. Cross-correlate ||omega_C(t)|| vs ||omega_I(t + td)|| over [-150ms, +150ms]
  const int num_shifts = 601;
  std::vector<double> shifts(num_shifts), corrs(num_shifts);
  int best_i = 0;
  double best_c = -2.0;
  std::vector<double> im_eval(cam_t.size());
  for (int si = 0; si < num_shifts; ++si) {
    double td = -0.15 + 0.0005 * si;
    shifts[si] = td;
    for (size_t k = 0; k < cam_t.size(); ++k) {
      im_eval[k] = interpLinear(imu_ts, imu_mag_s, cam_t[k] + td);
    }
    double c = pearsonCorr(cam_mag, im_eval);
    corrs[si] = c;
    if (c > best_c) {
      best_c = c;
      best_i = si;
    }
  }
  double best_td = shifts[best_i];
  if (best_i > 0 && best_i + 1 < num_shifts) {
    double y0 = corrs[best_i - 1], y1 = corrs[best_i], y2 = corrs[best_i + 1];
    double denom = y0 - 2.0 * y1 + y2;
    if (std::abs(denom) > 1e-12) {
      best_td += 0.5 * (y0 - y2) / denom * 0.0005;
    }
  }
  res.timeshift_cam_imu_s = best_td;
  res.mag_correlation = best_c;

  // 2. Iterative outlier-robust Wahba SVD: omega_C = R_CI * omega_I(t + td)
  std::vector<Eigen::Vector3d> iw(cam_t.size());
  std::vector<uint8_t> active(cam_t.size(), 0);
  int active_cnt = 0;
  for (size_t k = 0; k < cam_t.size(); ++k) {
    double tq = cam_t[k] + best_td;
    iw[k] = Eigen::Vector3d(interpLinear(imu_ts, imu_g_s[0], tq),
                            interpLinear(imu_ts, imu_g_s[1], tq),
                            interpLinear(imu_ts, imu_g_s[2], tq));
    if (iw[k].norm() > 0.15) {
      active[k] = 1;
      active_cnt++;
    }
  }
  if (active_cnt < 15) std::fill(active.begin(), active.end(), 1);

  std::vector<uint8_t> mask = active;
  Eigen::Matrix3d R_ci = Eigen::Matrix3d::Identity();
  for (int it = 0; it < 5; ++it) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (size_t k = 0; k < cam_t.size(); ++k) {
      if (mask[k]) H += iw[k] * cam_w[k].transpose();
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    R_ci = svd.matrixV() * svd.matrixU().transpose();
    if (R_ci.determinant() < 0.0) {
      Eigen::Matrix3d V = svd.matrixV();
      V.col(2) *= -1.0;
      R_ci = V * svd.matrixU().transpose();
    }

    std::vector<double> errs;
    for (size_t k = 0; k < cam_t.size(); ++k) {
      if (active[k]) errs.push_back((R_ci * iw[k] - cam_w[k]).norm());
    }
    double med = medianOf(errs);
    double thr = std::max(3.0 * med, 0.25);
    std::vector<uint8_t> next_mask(cam_t.size(), 0);
    int next_cnt = 0;
    for (size_t k = 0; k < cam_t.size(); ++k) {
      if (active[k] && (R_ci * iw[k] - cam_w[k]).norm() < thr) {
        next_mask[k] = 1;
        next_cnt++;
      }
    }
    if (next_cnt < 12) break;
    mask.swap(next_mask);
  }

  Eigen::Matrix3d R_ortho = nearestOrtho90(R_ci);
  Eigen::Matrix3d dR_o = R_ortho.transpose() * R_ci;
  double trace_c = std::clamp(0.5 * (dR_o.trace() - 1.0), -1.0, 1.0);
  res.angle_from_ortho_deg = std::acos(trace_c) * 180.0 / kPi;

  Eigen::Matrix3d R_final = snap_to_ortho ? R_ortho : R_ci;
  Eigen::Matrix3d R_ic = R_final.transpose();

  double sq_err = 0.0;
  int eval_cnt = 0;
  std::array<std::vector<double>, 3> pred_a, obs_a;
  for (size_t k = 0; k < cam_t.size(); ++k) {
    if (!mask[k]) continue;
    Eigen::Vector3d pc = R_final * iw[k];
    sq_err += (pc - cam_w[k]).squaredNorm();
    eval_cnt++;
    for (int a = 0; a < 3; ++a) {
      pred_a[a].push_back(pc(a));
      obs_a[a].push_back(cam_w[k](a));
    }
  }
  res.omega_rmse_rads = (eval_cnt > 0) ? std::sqrt(sq_err / eval_cnt) : 0.0;
  for (int a = 0; a < 3; ++a) {
    res.axis_correlations[a] = pearsonCorr(pred_a[a], obs_a[a]);
  }
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      res.R_ci_rowmajor[r * 3 + c] = R_final(r, c);
      res.R_ic_rowmajor[r * 3 + c] = R_ic(r, c);
      res.R_ci_ortho[r * 3 + c] = R_ortho(r, c);
    }
  }

  res.ok = (res.mag_correlation >= 0.70);
  res.message = res.ok
                    ? "相机-IMU 外参旋转与软件时偏标定成功"
                    : "相关性偏低（请确保对准纹理场景并充分旋转 Pitch/Yaw/Roll 三轴）";
  return res;
}

} // namespace ovpro
