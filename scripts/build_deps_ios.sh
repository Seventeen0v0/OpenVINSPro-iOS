#!/usr/bin/env bash
# Build all static ARM64 iOS dependencies for OpenVINSPro:
#   Eigen 3.4.0 + Boost 1.85.0 (CMake) + Ceres 2.1.0 (MINIGLOG) + OpenCV 4.10.0 + official rpng/open_vins
# Output prefix: ThirdParty/ios-arm64/{include,lib}
# Run on macOS with Xcode 15/16+ (or automatically inside GitHub Actions macos-15).
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PREFIX="$ROOT_DIR/ThirdParty/ios-arm64"
BUILD_ROOT="${BUILD_ROOT:-/tmp/ov_ios_build}"
NCPU="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
IOS_MIN="17.0"

mkdir -p "$PREFIX" "$BUILD_ROOT/src" "$BUILD_ROOT/build"

# Unified CMake toolchain for iPhoneOS ARM64 static libraries
TOOLCHAIN="$BUILD_ROOT/ios_arm64.cmake"
cat > "$TOOLCHAIN" <<EOF
set(CMAKE_SYSTEM_NAME iOS)
set(CMAKE_OSX_SYSROOT iphoneos)
set(CMAKE_OSX_ARCHITECTURES arm64)
set(CMAKE_OSX_DEPLOYMENT_TARGET "$IOS_MIN")
set(IOS_PLATFORM "OS")
set(IOS_DEPLOYMENT_TARGET "$IOS_MIN")
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_FIND_ROOT_PATH "$PREFIX")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
set(CMAKE_XCODE_ATTRIBUTE_CODE_SIGNING_ALLOWED NO)
set(CMAKE_XCODE_ATTRIBUTE_CODE_SIGNING_REQUIRED NO)
EOF

COMMON_CMAKE=(
  -G Ninja
  -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN"
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
  -DCMAKE_BUILD_TYPE=Release
  -DCMAKE_INSTALL_PREFIX="$PREFIX"
  -DCMAKE_PREFIX_PATH="$PREFIX"
  -DBUILD_SHARED_LIBS=OFF
  -DCMAKE_CXX_STANDARD=17
  -DCMAKE_CXX_STANDARD_REQUIRED=ON
)

download_and_extract() {
  local name="$1" url="$2" dest="$3"
  if [ -d "$dest" ]; then
    echo "=== [$name] already extracted ==="
    return
  fi
  echo "=== Downloading $name ==="
  local archive="$BUILD_ROOT/src/${name}.tar"
  curl -fSL --retry 5 --retry-delay 2 "$url" -o "$archive"
  mkdir -p "$dest"
  tar -xf "$archive" -C "$dest" --strip-components=1
  rm -f "$archive"
}

# 1. Eigen 3.4.0 (header-only)
if [ ! -f "$PREFIX/share/eigen3/cmake/Eigen3Config.cmake" ]; then
  download_and_extract "eigen-3.4.0" \
    "https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz" \
    "$BUILD_ROOT/src/eigen"
  cmake -S "$BUILD_ROOT/src/eigen" -B "$BUILD_ROOT/build/eigen" \
    "${COMMON_CMAKE[@]}" \
    -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_PKGCONFIG=OFF
  cmake --install "$BUILD_ROOT/build/eigen"
fi

# 2. Boost 1.85.0 (official CMake archive, libs + math chi_squared header used by OpenVINS)
if [ ! -f "$PREFIX/lib/libboost_filesystem.a" ]; then
  download_and_extract "boost-1.85.0" \
    "https://github.com/boostorg/boost/releases/download/boost-1.85.0/boost-1.85.0-cmake.tar.xz" \
    "$BUILD_ROOT/src/boost"
  cmake -S "$BUILD_ROOT/src/boost" -B "$BUILD_ROOT/build/boost" \
    "${COMMON_CMAKE[@]}" \
    -DBOOST_INCLUDE_LIBRARIES="filesystem;system;thread;date_time;atomic;chrono;math" \
    -DBOOST_ENABLE_MPI=OFF -DBOOST_ENABLE_PYTHON=OFF \
    -DBUILD_TESTING=OFF -DBOOST_RUNTIME_LINK=shared
  cmake --build "$BUILD_ROOT/build/boost" -j"$NCPU"
  cmake --install "$BUILD_ROOT/build/boost"
fi

# 3. Ceres Solver 2.1.0 (MINIGLOG + EIGENSPARSE, zero external glog/gflags/suitesparse)
if [ ! -f "$PREFIX/lib/libceres.a" ]; then
  download_and_extract "ceres-2.1.0" \
    "https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.1.0.tar.gz" \
    "$BUILD_ROOT/src/ceres"
  cmake -S "$BUILD_ROOT/src/ceres" -B "$BUILD_ROOT/build/ceres" \
    "${COMMON_CMAKE[@]}" \
    -DMINIGLOG=ON \
    -DEIGENSPARSE=ON \
    -DACCELERATESPARSE=OFF \
    -DSUITESPARSE=OFF \
    -DCXSPARSE=OFF \
    -DLAPACK=OFF \
    -DGFLAGS=OFF \
    -DSCHUR_SPECIALIZATIONS=ON \
    -DBUILD_TESTING=OFF \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_BENCHMARKS=OFF \
    -DBUILD_DOCUMENTATION=OFF \
    -DCERES_THREADING_MODEL=CXX_THREADS
  cmake --build "$BUILD_ROOT/build/ceres" -j"$NCPU"
  cmake --install "$BUILD_ROOT/build/ceres"
fi

# 4. OpenCV 4.10.0 (minimal static modules for OpenVINS + JPEG/PNG + calibration)
if [ ! -f "$PREFIX/lib/libopencv_core.a" ]; then
  download_and_extract "opencv-4.10.0" \
    "https://github.com/opencv/opencv/archive/refs/tags/4.10.0.tar.gz" \
    "$BUILD_ROOT/src/opencv"
  cmake -S "$BUILD_ROOT/src/opencv" -B "$BUILD_ROOT/build/opencv" \
    "${COMMON_CMAKE[@]}" \
    -DBUILD_LIST="core,imgproc,calib3d,video,features2d,flann,imgcodecs,highgui" \
    -DAPPLE_FRAMEWORK=OFF \
    -DBUILD_opencv_world=OFF \
    -DBUILD_opencv_apps=OFF \
    -DBUILD_TESTS=OFF \
    -DBUILD_PERF_TESTS=OFF \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_DOCS=OFF \
    -DBUILD_JAVA=OFF \
    -DBUILD_opencv_python2=OFF \
    -DBUILD_opencv_python3=OFF \
    -DWITH_ADE=OFF \
    -DWITH_IPP=OFF \
    -DWITH_ITT=OFF \
    -DWITH_OPENCL=OFF \
    -DWITH_OPENEXR=OFF \
    -DWITH_PROTOBUF=OFF -DBUILD_PROTOBUF=OFF \
    -DBUILD_opencv_dnn=OFF \
    -DWITH_TIFF=OFF \
    -DWITH_WEBP=OFF \
    -DWITH_OPENJPEG=OFF \
    -DWITH_JASPER=OFF \
    -DWITH_AVFOUNDATION=OFF \
    -DWITH_IMAGEIO=OFF \
    -DWITH_FFMPEG=OFF \
    -DWITH_QT=OFF \
    -DWITH_GTK=OFF \
    -DWITH_COCOA=OFF \
    -DWITH_JPEG=ON -DBUILD_JPEG=ON \
    -DWITH_PNG=ON -DBUILD_PNG=ON \
    -DBUILD_ZLIB=ON \
    -DWITH_KLEIDICV=OFF \
    -DWITH_CAROTENE=OFF \
    -DCV_ENABLE_INTRINSICS=ON
  cmake --build "$BUILD_ROOT/build/opencv" -j"$NCPU"
  cmake --install "$BUILD_ROOT/build/opencv"
fi

# Merge OpenCV + 3rdparty static archives & Boost static archives for bulletproof Xcode linking
echo "=== Merging OpenCV & Boost static archives with libtool ==="
rm -f "$PREFIX/lib/libopencv_all.a" "$PREFIX/lib/libboost_all.a"
libtool -static -o "$PREFIX/lib/libopencv_all.a" "$PREFIX/lib/"libopencv_*.a "$PREFIX/lib/opencv4/3rdparty/"*.a
libtool -static -o "$PREFIX/lib/libboost_all.a" "$PREFIX/lib/"libboost_*.a

# 5. Official upstream rpng/open_vins (static libov_msckf_lib.a, ENABLE_ROS=OFF)
if [ ! -f "$PREFIX/lib/libov_msckf_lib.a" ]; then
  if [ ! -d "$BUILD_ROOT/src/open_vins/.git" ]; then
    git clone --depth 1 --filter=blob:none --sparse \
      https://github.com/rpng/open_vins.git "$BUILD_ROOT/src/open_vins"
    (cd "$BUILD_ROOT/src/open_vins" && git sparse-checkout set ov_core ov_init ov_msckf config)
  fi

  # Patch ov_msckf for Apple Clang C++17 static iOS build (remove GCC-only -fsee, switch SHARED -> STATIC)
  python3 - "$BUILD_ROOT/src/open_vins" <<'PY'
import re, sys
from pathlib import Path

root = Path(sys.argv[1])
cm = root / "ov_msckf/CMakeLists.txt"
txt = cm.read_text()
txt = re.sub(r'cmake_minimum_required\(VERSION [^\)]+\)', 'cmake_minimum_required(VERSION 3.16)', txt)
txt = re.sub(r'set\(CMAKE_CXX_STANDARD \d+\)', 'set(CMAKE_CXX_STANDARD 17)', txt)
txt = txt.replace('-O3 -fsee -fomit-frame-pointer -fno-signed-zeros -fno-math-errno -funroll-loops',
                  '-O3 -DNDEBUG -fno-math-errno')
txt = txt.replace('-g3 -Wall -Wuninitialized -fno-omit-frame-pointer',
                  '-g0 -Wall -Wno-deprecated-declarations')
cm.write_text(txt)

ros1 = root / "ov_msckf/cmake/ROS1.cmake"
rtxt = ros1.read_text()
rtxt = re.sub(r'cmake_minimum_required\(VERSION [^\)]+\)', 'cmake_minimum_required(VERSION 3.16)', rtxt)
rtxt = rtxt.replace('add_library(ov_msckf_lib SHARED ${LIBRARY_SOURCES} ${LIBRARY_HEADERS})',
                    'add_library(ov_msckf_lib STATIC ${LIBRARY_SOURCES} ${LIBRARY_HEADERS})')
# Drop unused simulation/test executables (on iOS CMake marks executables as MACOSX_BUNDLE requiring BUNDLE DESTINATION)
marker = '# Make binary files!'
if marker in rtxt:
    rtxt = rtxt[:rtxt.index(marker)]
ros1.write_text(rtxt)
print("Patched OpenVINS CMakeLists for static iOS ARM64 build.")
PY

  cmake -S "$BUILD_ROOT/src/open_vins/ov_msckf" -B "$BUILD_ROOT/build/open_vins" \
    "${COMMON_CMAKE[@]}" \
    -DCMAKE_CXX_FLAGS="-I$PREFIX/include -I$PREFIX/include/eigen3 -I$PREFIX/include/opencv4" \
    -DENABLE_ROS=OFF \
    -DENABLE_ARUCO_TAGS=OFF
  cmake --build "$BUILD_ROOT/build/open_vins" --target ov_msckf_lib -j"$NCPU"

  mkdir -p "$PREFIX/lib" "$PREFIX/include/open_vins"
  cp "$BUILD_ROOT/build/open_vins/libov_msckf_lib.a" "$PREFIX/lib/"
  python3 - "$BUILD_ROOT/src/open_vins" "$PREFIX/include/open_vins" <<'PY'
import shutil, sys
from pathlib import Path
src_root, dst_root = Path(sys.argv[1]), Path(sys.argv[2])
cnt = 0
for sub in ("ov_core", "ov_init", "ov_msckf"):
    base = src_root / sub / "src"
    for f in base.rglob("*"):
        if f.is_file() and f.suffix in (".h", ".hpp"):
            out = dst_root / f.relative_to(base)
            out.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(f, out)
            cnt += 1
print(f"Copied {cnt} OpenVINS header files.")
PY
fi

echo "=== VERIFYING BUILT iOS ARM64 STATIC LIBRARIES ==="
ls -lh "$PREFIX/lib/"libov_msckf_lib.a "$PREFIX/lib/"libceres.a "$PREFIX/lib/"libopencv_all.a "$PREFIX/lib/"libboost_all.a
echo "=== ALL iOS ARM64 DEPENDENCIES READY AT $PREFIX ==="
