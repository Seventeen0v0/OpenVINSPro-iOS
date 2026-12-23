#include "OpenVINSEngine.hpp"
#include "OpenVINSCalibrator.hpp"

#import "OVBridge.h"
#include <cstring>
#include <mutex>

@implementation OVPosePointObj
@end

@implementation OVStateSnapshotObj
@end

@implementation OVStaticImuResultObj
@end

@implementation OVSixPosImuResultObj
@end

@implementation OVCheckerboardResultObj
@end

@implementation OVCamIntrinsicsResultObj
@end

@implementation OVCamImuSyncResultObj
@end

@implementation OVBridge {
  ovpro::OpenVINSEngine _engine;
  std::mutex _calibMtx;
  std::vector<ovpro::CamFrameRaw> _calibFrames;
  std::vector<ovpro::ImuSampleRaw> _calibImu;
}

- (BOOL)startWithEstimatorConfig:(NSString *)estimatorConfigPath
                        imuCalib:(NSString *)imuCalibPath
                      trajOutput:(NSString *)trajOutputPath
                  eurocRecordDir:(NSString *)eurocRecordDir
                     jpegQuality:(NSInteger)jpegQuality
                        maxVizHz:(double)maxVizHz {
  return _engine.start(
      std::string([estimatorConfigPath UTF8String]),
      std::string([imuCalibPath UTF8String]),
      std::string([trajOutputPath UTF8String]),
      std::string([eurocRecordDir UTF8String]),
      static_cast<int>(jpegQuality),
      maxVizHz) ? YES : NO;
}

- (void)stop {
  _engine.stop();
}

- (BOOL)isRunning {
  return _engine.isRunning() ? YES : NO;
}

- (NSString *)lastError {
  return [NSString stringWithUTF8String:_engine.lastError().c_str()];
}

- (void)feedImuWithTimestamp:(double)timestamp
                          ax:(double)ax ay:(double)ay az:(double)az
                          gx:(double)gx gy:(double)gy gz:(double)gz {
  _engine.feedImu(timestamp, ax, ay, az, gx, gy, gz);
}

- (void)feedCameraPixelBuffer:(CVPixelBufferRef)pixelBuffer
                    timestamp:(double)timestamp
                   exposureMs:(double)exposureMs {
  if (!pixelBuffer) return;
  CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
  const uint8_t *base = nullptr;
  int width = 0, height = 0, stride = 0;
  if (CVPixelBufferIsPlanar(pixelBuffer)) {
    base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0));
    width = static_cast<int>(CVPixelBufferGetWidthOfPlane(pixelBuffer, 0));
    height = static_cast<int>(CVPixelBufferGetHeightOfPlane(pixelBuffer, 0));
    stride = static_cast<int>(CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0));
  } else {
    base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(pixelBuffer));
    width = static_cast<int>(CVPixelBufferGetWidth(pixelBuffer));
    height = static_cast<int>(CVPixelBufferGetHeight(pixelBuffer));
    stride = static_cast<int>(CVPixelBufferGetBytesPerRow(pixelBuffer));
  }
  if (base && width > 0 && height > 0) {
    _engine.feedCamera(timestamp, exposureMs, base, width, height, stride);
  }
  CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
}

- (OVStateSnapshotObj *)getSnapshot {
  ovpro::StateSnapshot s = _engine.getSnapshot();
  OVStateSnapshotObj *obj = [[OVStateSnapshotObj alloc] init];
  obj.running = s.running ? YES : NO;
  obj.initialized = s.initialized ? YES : NO;
  obj.elapsed = s.elapsed;
  obj.posX = s.pos[0]; obj.posY = s.pos[1]; obj.posZ = s.pos[2];
  obj.qx = s.quat[0]; obj.qy = s.quat[1]; obj.qz = s.quat[2]; obj.qw = s.quat[3];
  obj.velX = s.vel[0]; obj.velY = s.vel[1]; obj.velZ = s.vel[2];
  obj.speed = s.speed;
  obj.tdMs = s.td_ms;
  obj.slamCount = s.slam_count;
  obj.vioHz = s.vio_hz;
  obj.procMs = s.proc_ms;
  obj.imuHz = s.imu_hz;
  obj.expMs = s.exp_ms;
  obj.camRx = s.cam_rx;
  obj.dropCount = s.drop_count;
  obj.poseCount = s.pose_count;
  obj.bgX = s.bg[0]; obj.bgY = s.bg[1]; obj.bgZ = s.bg[2];
  obj.baX = s.ba[0]; obj.baY = s.ba[1]; obj.baZ = s.ba[2];

  NSMutableArray<NSArray<NSNumber *> *> *pts = [NSMutableArray arrayWithCapacity:s.slam_pts.size()];
  for (const auto &p : s.slam_pts) {
    [pts addObject:@[@(p[0]), @(p[1]), @(p[2])]];
  }
  obj.slamPoints = pts;
  return obj;
}

- (NSArray<OVPosePointObj *> *)getTrajectorySince:(NSUInteger)sinceIndex
                                         outTotal:(NSUInteger *)outTotal {
  size_t total = 0;
  auto vec = _engine.getTrajectorySince(static_cast<size_t>(sinceIndex), total);
  if (outTotal) *outTotal = static_cast<NSUInteger>(total);

  NSMutableArray<OVPosePointObj *> *arr = [NSMutableArray arrayWithCapacity:vec.size()];
  for (const auto &p : vec) {
    OVPosePointObj *o = [[OVPosePointObj alloc] init];
    o.tRel = p.t_rel;
    o.timestamp = p.timestamp;
    o.x = p.x; o.y = p.y; o.z = p.z;
    o.qx = p.qx; o.qy = p.qy; o.qz = p.qz; o.qw = p.qw;
    o.speed = p.speed;
    [arr addObject:o];
  }
  return arr;
}

- (nullable NSData *)getLatestVizJpegWithOutSeq:(uint64_t *)outSeq {
  std::vector<uint8_t> buf;
  uint64_t seq = 0;
  if (!_engine.getLatestVizJpeg(buf, seq)) return nil;
  if (outSeq) *outSeq = seq;
  return [NSData dataWithBytes:buf.data() length:buf.size()];
}

// MARK: - Calibration Bridges

+ (OVStaticImuResultObj *)calibrateImuStaticFromFlatArray:(NSArray<NSNumber *> *)flatSamples7
                                            inflateFactor:(double)inflateFactor {
  const NSUInteger n = flatSamples7.count / 7;
  std::vector<ovpro::ImuSampleRaw> samples;
  samples.reserve(n);
  for (NSUInteger i = 0; i < n; ++i) {
    ovpro::ImuSampleRaw s;
    s.timestamp_s = flatSamples7[i * 7 + 0].doubleValue;
    s.ax = flatSamples7[i * 7 + 1].doubleValue;
    s.ay = flatSamples7[i * 7 + 2].doubleValue;
    s.az = flatSamples7[i * 7 + 3].doubleValue;
    s.gx = flatSamples7[i * 7 + 4].doubleValue;
    s.gy = flatSamples7[i * 7 + 5].doubleValue;
    s.gz = flatSamples7[i * 7 + 6].doubleValue;
    samples.push_back(s);
  }
  auto r = ovpro::OpenVINSCalibrator::calibrateImuStatic(samples, inflateFactor);
  OVStaticImuResultObj *o = [[OVStaticImuResultObj alloc] init];
  o.ok = r.ok ? YES : NO;
  o.message = [NSString stringWithUTF8String:r.message.c_str()];
  o.effRateHz = r.eff_rate_hz;
  o.durationS = r.duration_s;
  o.gyroBias = @[@(r.gyro_bias[0]), @(r.gyro_bias[1]), @(r.gyro_bias[2])];
  o.accelMean = @[@(r.accel_mean[0]), @(r.accel_mean[1]), @(r.accel_mean[2])];
  o.gyroNoiseRaw = r.gyro_noise_raw;
  o.gyroRwRaw = r.gyro_rw_raw;
  o.accelNoiseRaw = r.accel_noise_raw;
  o.accelRwRaw = r.accel_rw_raw;
  o.gyroNoiseOv = r.gyro_noise_ov;
  o.gyroRwOv = r.gyro_rw_ov;
  o.accelNoiseOv = r.accel_noise_ov;
  o.accelRwOv = r.accel_rw_ov;
  o.motionWarnings = r.motion_warnings;
  return o;
}

+ (OVSixPosImuResultObj *)solveImu6PosWithFaceAccMeans:(NSArray<NSArray<NSNumber *> *> *)faceAccMeans
                                         faceGyrMeans:(NSArray<NSArray<NSNumber *> *> *)faceGyrMeans
                                           gravityMag:(double)gravityMag {
  std::array<std::array<double, 3>, 6> acc{}, gyr{};
  for (NSUInteger k = 0; k < 6 && k < faceAccMeans.count && k < faceGyrMeans.count; ++k) {
    for (NSUInteger j = 0; j < 3; ++j) {
      acc[k][j] = faceAccMeans[k][j].doubleValue;
      gyr[k][j] = faceGyrMeans[k][j].doubleValue;
    }
  }
  auto r = ovpro::OpenVINSCalibrator::solveImu6Pos(acc, gyr, gravityMag);
  OVSixPosImuResultObj *o = [[OVSixPosImuResultObj alloc] init];
  o.ok = r.ok ? YES : NO;
  o.message = [NSString stringWithUTF8String:r.message.c_str()];
  o.accelBias = @[@(r.accel_bias[0]), @(r.accel_bias[1]), @(r.accel_bias[2])];
  o.accelScale = @[@(r.accel_scale[0]), @(r.accel_scale[1]), @(r.accel_scale[2])];
  o.gyroBias = @[@(r.gyro_bias[0]), @(r.gyro_bias[1]), @(r.gyro_bias[2])];
  NSMutableArray<NSNumber *> *rn = [NSMutableArray arrayWithCapacity:6];
  NSMutableArray<NSNumber *> *cn = [NSMutableArray arrayWithCapacity:6];
  for (int i = 0; i < 6; ++i) {
    [rn addObject:@(r.raw_norms[i])];
    [cn addObject:@(r.cal_norms[i])];
  }
  o.rawNorms = rn;
  o.calNorms = cn;
  return o;
}

+ (OVCheckerboardResultObj *)detectCheckerboardOnPixelBuffer:(CVPixelBufferRef)pixelBuffer
                                                        cols:(NSInteger)cols
                                                        rows:(NSInteger)rows
                                               renderPreview:(BOOL)renderPreview {
  OVCheckerboardResultObj *o = [[OVCheckerboardResultObj alloc] init];
  o.found = NO;
  o.cornersXY = @[];
  if (!pixelBuffer) return o;

  CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
  const uint8_t *base = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0))
      : static_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(pixelBuffer));
  int width = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetWidthOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetWidth(pixelBuffer));
  int height = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetHeightOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetHeight(pixelBuffer));
  int stride = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetBytesPerRow(pixelBuffer));

  auto r = ovpro::OpenVINSCalibrator::detectCheckerboard(
      base, width, height, stride, static_cast<int>(cols), static_cast<int>(rows), renderPreview ? true : false);
  CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);

  o.found = r.found ? YES : NO;
  o.centerX = r.center_x;
  o.centerY = r.center_y;
  NSMutableArray<NSNumber *> *cxy = [NSMutableArray arrayWithCapacity:r.corners_xy.size()];
  for (float v : r.corners_xy) [cxy addObject:@(v)];
  o.cornersXY = cxy;
  if (!r.preview_jpeg.empty()) {
    o.previewJpeg = [NSData dataWithBytes:r.preview_jpeg.data() length:r.preview_jpeg.size()];
  }
  return o;
}

+ (OVCamIntrinsicsResultObj *)solveCameraIntrinsicsWithViews:(NSArray<NSArray<NSNumber *> *> *)viewsCornersXY
                                                       width:(NSInteger)width
                                                      height:(NSInteger)height
                                                        cols:(NSInteger)cols
                                                        rows:(NSInteger)rows
                                                 squareSizeM:(double)squareSizeM
                                                   isFisheye:(BOOL)isFisheye {
  std::vector<std::vector<float>> views;
  views.reserve(viewsCornersXY.count);
  for (NSArray<NSNumber *> *arr in viewsCornersXY) {
    std::vector<float> v;
    v.reserve(arr.count);
    for (NSNumber *num in arr) v.push_back(num.floatValue);
    views.push_back(std::move(v));
  }
  auto r = ovpro::OpenVINSCalibrator::solveCameraIntrinsics(
      views, static_cast<int>(width), static_cast<int>(height),
      static_cast<int>(cols), static_cast<int>(rows), squareSizeM, isFisheye ? true : false);

  OVCamIntrinsicsResultObj *o = [[OVCamIntrinsicsResultObj alloc] init];
  o.ok = r.ok ? YES : NO;
  o.message = [NSString stringWithUTF8String:r.message.c_str()];
  o.width = r.width; o.height = r.height;
  o.fx = r.fx; o.fy = r.fy; o.cx = r.cx; o.cy = r.cy;
  o.k1 = r.k1; o.k2 = r.k2; o.p1 = r.p1; o.p2 = r.p2;
  o.rmsePx = r.rmse_px;
  return o;
}

- (void)resetCamImuCalibBuffer {
  std::lock_guard<std::mutex> lk(_calibMtx);
  _calibFrames.clear();
  _calibImu.clear();
}

- (void)appendCamImuCalibImuTimestamp:(double)timestamp
                                   ax:(double)ax ay:(double)ay az:(double)az
                                   gx:(double)gx gy:(double)gy gz:(double)gz {
  std::lock_guard<std::mutex> lk(_calibMtx);
  if (_calibImu.size() < 20000) {
    _calibImu.push_back({timestamp, ax, ay, az, gx, gy, gz});
  }
}

- (void)appendCamImuCalibFramePixelBuffer:(CVPixelBufferRef)pixelBuffer
                                timestamp:(double)timestamp {
  if (!pixelBuffer) return;
  CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
  const uint8_t *base = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0))
      : static_cast<const uint8_t *>(CVPixelBufferGetBaseAddress(pixelBuffer));
  int width = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetWidthOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetWidth(pixelBuffer));
  int height = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetHeightOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetHeight(pixelBuffer));
  int stride = CVPixelBufferIsPlanar(pixelBuffer)
      ? static_cast<int>(CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0))
      : static_cast<int>(CVPixelBufferGetBytesPerRow(pixelBuffer));

  if (base && width > 0 && height > 0) {
    ovpro::CamFrameRaw f;
    f.timestamp_s = timestamp;
    f.width = width;
    f.height = height;
    f.gray.resize(static_cast<size_t>(width) * static_cast<size_t>(height));
    for (int r = 0; r < height; ++r) {
      std::memcpy(f.gray.data() + static_cast<size_t>(r) * width,
                  base + static_cast<size_t>(r) * stride,
                  static_cast<size_t>(width));
    }
    std::lock_guard<std::mutex> lk(_calibMtx);
    if (_calibFrames.size() < 600) {
      _calibFrames.push_back(std::move(f));
    }
  }
  CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
}

- (NSInteger)camImuCalibFrameCount {
  std::lock_guard<std::mutex> lk(_calibMtx);
  return static_cast<NSInteger>(_calibFrames.size());
}

- (NSInteger)camImuCalibImuCount {
  std::lock_guard<std::mutex> lk(_calibMtx);
  return static_cast<NSInteger>(_calibImu.size());
}

- (OVCamImuSyncResultObj *)solveCamImuCalibWithGyroBias:(NSArray<NSNumber *> *)gyroBias
                                             intrinsics:(NSArray<NSNumber *> *)intrinsics
                                             distortion:(NSArray<NSNumber *> *)distortion
                                            snapToOrtho:(BOOL)snapToOrtho
                                              isFisheye:(BOOL)isFisheye {
  std::vector<ovpro::CamFrameRaw> frames;
  std::vector<ovpro::ImuSampleRaw> imus;
  {
    std::lock_guard<std::mutex> lk(_calibMtx);
    frames = _calibFrames;
    imus = _calibImu;
  }
  std::array<double, 3> gb = {0, 0, 0};
  std::array<double, 4> intr = {450, 450, 320, 240};
  std::array<double, 4> dist = {0, 0, 0, 0};
  if (gyroBias.count >= 3) {
    gb = {gyroBias[0].doubleValue, gyroBias[1].doubleValue, gyroBias[2].doubleValue};
  }
  if (intrinsics.count >= 4) {
    intr = {intrinsics[0].doubleValue, intrinsics[1].doubleValue, intrinsics[2].doubleValue, intrinsics[3].doubleValue};
  }
  if (distortion.count >= 4) {
    dist = {distortion[0].doubleValue, distortion[1].doubleValue, distortion[2].doubleValue, distortion[3].doubleValue};
  }

  auto r = ovpro::OpenVINSCalibrator::solveCamImuSyncAndRotation(
      frames, imus, gb, intr, dist, snapToOrtho ? true : false, isFisheye ? true : false);

  OVCamImuSyncResultObj *o = [[OVCamImuSyncResultObj alloc] init];
  o.ok = r.ok ? YES : NO;
  o.message = [NSString stringWithUTF8String:r.message.c_str()];
  o.validPairs = r.valid_pairs;
  o.totalPairs = r.total_pairs;
  o.timeshiftCamImuS = r.timeshift_cam_imu_s;
  o.magCorrelation = r.mag_correlation;
  o.axisCorrelations = @[@(r.axis_correlations[0]), @(r.axis_correlations[1]), @(r.axis_correlations[2])];
  o.omegaRmseRads = r.omega_rmse_rads;
  o.angleFromOrthoDeg = r.angle_from_ortho_deg;

  NSMutableArray<NSNumber *> *rci = [NSMutableArray arrayWithCapacity:9];
  NSMutableArray<NSNumber *> *ric = [NSMutableArray arrayWithCapacity:9];
  NSMutableArray<NSNumber *> *rorth = [NSMutableArray arrayWithCapacity:9];
  for (int i = 0; i < 9; ++i) {
    [rci addObject:@(r.R_ci_rowmajor[i])];
    [ric addObject:@(r.R_ic_rowmajor[i])];
    [rorth addObject:@(r.R_ci_ortho[i])];
  }
  o.rCiRowMajor = rci;
  o.rIcRowMajor = ric;
  o.rCiOrtho = rorth;
  return o;
}

@end
