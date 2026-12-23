#import <Foundation/Foundation.h>
#import <CoreVideo/CoreVideo.h>

NS_ASSUME_NONNULL_BEGIN

@interface OVPosePointObj : NSObject
@property (nonatomic) double tRel;
@property (nonatomic) double timestamp;
@property (nonatomic) double x;
@property (nonatomic) double y;
@property (nonatomic) double z;
@property (nonatomic) double qx;
@property (nonatomic) double qy;
@property (nonatomic) double qz;
@property (nonatomic) double qw;
@property (nonatomic) double speed;
@end

@interface OVStateSnapshotObj : NSObject
@property (nonatomic) BOOL running;
@property (nonatomic) BOOL initialized;
@property (nonatomic) double elapsed;
@property (nonatomic) double posX;
@property (nonatomic) double posY;
@property (nonatomic) double posZ;
@property (nonatomic) double qx;
@property (nonatomic) double qy;
@property (nonatomic) double qz;
@property (nonatomic) double qw;
@property (nonatomic) double velX;
@property (nonatomic) double velY;
@property (nonatomic) double velZ;
@property (nonatomic) double speed;
@property (nonatomic) double tdMs;
@property (nonatomic) NSInteger slamCount;
@property (nonatomic) double vioHz;
@property (nonatomic) double procMs;
@property (nonatomic) double imuHz;
@property (nonatomic) double expMs;
@property (nonatomic) uint64_t camRx;
@property (nonatomic) uint64_t dropCount;
@property (nonatomic) uint64_t poseCount;
@property (nonatomic) double bgX;
@property (nonatomic) double bgY;
@property (nonatomic) double bgZ;
@property (nonatomic) double baX;
@property (nonatomic) double baY;
@property (nonatomic) double baZ;
@property (nonatomic, copy) NSArray<NSArray<NSNumber *> *> *slamPoints;
@end

@interface OVStaticImuResultObj : NSObject
@property (nonatomic) BOOL ok;
@property (nonatomic, copy) NSString *message;
@property (nonatomic) double effRateHz;
@property (nonatomic) double durationS;
@property (nonatomic, copy) NSArray<NSNumber *> *gyroBias;
@property (nonatomic, copy) NSArray<NSNumber *> *accelMean;
@property (nonatomic) double gyroNoiseRaw;
@property (nonatomic) double gyroRwRaw;
@property (nonatomic) double accelNoiseRaw;
@property (nonatomic) double accelRwRaw;
@property (nonatomic) double gyroNoiseOv;
@property (nonatomic) double gyroRwOv;
@property (nonatomic) double accelNoiseOv;
@property (nonatomic) double accelRwOv;
@property (nonatomic) NSInteger motionWarnings;
@end

@interface OVSixPosImuResultObj : NSObject
@property (nonatomic) BOOL ok;
@property (nonatomic, copy) NSString *message;
@property (nonatomic, copy) NSArray<NSNumber *> *accelBias;
@property (nonatomic, copy) NSArray<NSNumber *> *accelScale;
@property (nonatomic, copy) NSArray<NSNumber *> *gyroBias;
@property (nonatomic, copy) NSArray<NSNumber *> *rawNorms;
@property (nonatomic, copy) NSArray<NSNumber *> *calNorms;
@end

@interface OVCheckerboardResultObj : NSObject
@property (nonatomic) BOOL found;
@property (nonatomic) float centerX;
@property (nonatomic) float centerY;
@property (nonatomic, copy) NSArray<NSNumber *> *cornersXY;
@property (nonatomic, strong, nullable) NSData *previewJpeg;
@end

@interface OVCamIntrinsicsResultObj : NSObject
@property (nonatomic) BOOL ok;
@property (nonatomic, copy) NSString *message;
@property (nonatomic) NSInteger width;
@property (nonatomic) NSInteger height;
@property (nonatomic) double fx;
@property (nonatomic) double fy;
@property (nonatomic) double cx;
@property (nonatomic) double cy;
@property (nonatomic) double k1;
@property (nonatomic) double k2;
@property (nonatomic) double p1;
@property (nonatomic) double p2;
@property (nonatomic) double rmsePx;
@end

@interface OVCamImuSyncResultObj : NSObject
@property (nonatomic) BOOL ok;
@property (nonatomic, copy) NSString *message;
@property (nonatomic) NSInteger validPairs;
@property (nonatomic) NSInteger totalPairs;
@property (nonatomic) double timeshiftCamImuS;
@property (nonatomic) double magCorrelation;
@property (nonatomic, copy) NSArray<NSNumber *> *axisCorrelations;
@property (nonatomic) double omegaRmseRads;
@property (nonatomic) double angleFromOrthoDeg;
@property (nonatomic, copy) NSArray<NSNumber *> *rCiRowMajor;
@property (nonatomic, copy) NSArray<NSNumber *> *rIcRowMajor;
@property (nonatomic, copy) NSArray<NSNumber *> *rCiOrtho;
@end

@interface OVBridge : NSObject

// MARK: - Live OpenVINS Engine
- (BOOL)startWithEstimatorConfig:(NSString *)estimatorConfigPath
                        imuCalib:(NSString *)imuCalibPath
                      trajOutput:(NSString *)trajOutputPath
                  eurocRecordDir:(NSString *)eurocRecordDir
                     jpegQuality:(NSInteger)jpegQuality
                        maxVizHz:(double)maxVizHz
    NS_SWIFT_NAME(start(withEstimatorConfig:imuCalib:trajOutput:eurocRecordDir:jpegQuality:maxVizHz:));

- (void)stop NS_SWIFT_NAME(stop());
- (BOOL)isRunning NS_SWIFT_NAME(isRunning());
- (NSString *)lastError NS_SWIFT_NAME(lastError());

- (void)feedImuWithTimestamp:(double)timestamp
                          ax:(double)ax ay:(double)ay az:(double)az
                          gx:(double)gx gy:(double)gy gz:(double)gz
    NS_SWIFT_NAME(feedImu(withTimestamp:ax:ay:az:gx:gy:gz:));

- (void)feedCameraPixelBuffer:(CVPixelBufferRef)pixelBuffer
                    timestamp:(double)timestamp
                   exposureMs:(double)exposureMs
    NS_SWIFT_NAME(feedCameraPixelBuffer(_:timestamp:exposureMs:));

- (OVStateSnapshotObj *)getSnapshot NS_SWIFT_NAME(getSnapshot());

- (NSArray<OVPosePointObj *> *)getTrajectorySince:(NSUInteger)sinceIndex
                                         outTotal:(NSUInteger *)outTotal
    NS_SWIFT_NAME(getTrajectory(since:outTotal:));

- (nullable NSData *)getLatestVizJpegWithOutSeq:(uint64_t *)outSeq
    NS_SWIFT_NAME(getLatestVizJpeg(withOutSeq:));

// MARK: - 4-Stage Calibration APIs
+ (OVStaticImuResultObj *)calibrateImuStaticFromFlatArray:(NSArray<NSNumber *> *)flatSamples7
                                            inflateFactor:(double)inflateFactor
    NS_SWIFT_NAME(calibrateImuStatic(fromFlatArray:inflateFactor:));

+ (OVSixPosImuResultObj *)solveImu6PosWithFaceAccMeans:(NSArray<NSArray<NSNumber *> *> *)faceAccMeans
                                         faceGyrMeans:(NSArray<NSArray<NSNumber *> *> *)faceGyrMeans
                                           gravityMag:(double)gravityMag
    NS_SWIFT_NAME(solveImu6Pos(withFaceAccMeans:faceGyrMeans:gravityMag:));

+ (OVCheckerboardResultObj *)detectCheckerboardOnPixelBuffer:(CVPixelBufferRef)pixelBuffer
                                                        cols:(NSInteger)cols
                                                        rows:(NSInteger)rows
                                               renderPreview:(BOOL)renderPreview
    NS_SWIFT_NAME(detectCheckerboard(onPixelBuffer:cols:rows:renderPreview:));

+ (OVCamIntrinsicsResultObj *)solveCameraIntrinsicsWithViews:(NSArray<NSArray<NSNumber *> *> *)viewsCornersXY
                                                       width:(NSInteger)width
                                                      height:(NSInteger)height
                                                        cols:(NSInteger)cols
                                                        rows:(NSInteger)rows
                                                 squareSizeM:(double)squareSizeM
                                                   isFisheye:(BOOL)isFisheye
    NS_SWIFT_NAME(solveCameraIntrinsics(withViews:width:height:cols:rows:squareSizeM:isFisheye:));

/// Session buffer for Stage 4 (Cam-IMU rotation & unsynchronized time offset)
- (void)resetCamImuCalibBuffer NS_SWIFT_NAME(resetCamImuCalibBuffer());

- (void)appendCamImuCalibImuTimestamp:(double)timestamp
                                   ax:(double)ax ay:(double)ay az:(double)az
                                   gx:(double)gx gy:(double)gy gz:(double)gz
    NS_SWIFT_NAME(appendCamImuCalibImuTimestamp(_:ax:ay:az:gx:gy:gz:));

- (void)appendCamImuCalibFramePixelBuffer:(CVPixelBufferRef)pixelBuffer
                                timestamp:(double)timestamp
    NS_SWIFT_NAME(appendCamImuCalibFramePixelBuffer(_:timestamp:));

- (NSInteger)camImuCalibFrameCount NS_SWIFT_NAME(camImuCalibFrameCount());
- (NSInteger)camImuCalibImuCount NS_SWIFT_NAME(camImuCalibImuCount());

- (OVCamImuSyncResultObj *)solveCamImuCalibWithGyroBias:(NSArray<NSNumber *> *)gyroBias
                                             intrinsics:(NSArray<NSNumber *> *)intrinsics
                                             distortion:(NSArray<NSNumber *> *)distortion
                                            snapToOrtho:(BOOL)snapToOrtho
                                              isFisheye:(BOOL)isFisheye
    NS_SWIFT_NAME(solveCamImuCalib(withGyroBias:intrinsics:distortion:snapToOrtho:isFisheye:));

@end

NS_ASSUME_NONNULL_END
