#!/usr/bin/env bash
# Builds the C++ dependencies of native/vins into the image (run once by the
# Containerfile). Headers-only libraries are shared by both targets:
#   /opt/deps/eigen, /opt/deps/boost
# Compiled libraries are per target:
#   $DEPS_HOST     Ceres, OpenCV (from source)            x86_64, libstdc++
#   $DEPS_ANDROID  Ceres, OpenCV (official Android SDK    arm64-v8a, c++_shared
#                  in opencv/sdk/native)
set -euo pipefail

src=/tmp/deps_src
mkdir -p "${src}"
jobs="$(nproc)"
toolchain="${ANDROID_NDK_HOME}/build/cmake/android.toolchain.cmake"
android_flags=(
    -DCMAKE_TOOLCHAIN_FILE="${toolchain}"
    -DANDROID_ABI=arm64-v8a
    -DANDROID_PLATFORM="android-${ANDROID_API}"
    -DANDROID_STL=c++_shared
    # The NDK toolchain only searches packages under the find root path.
    -DCMAKE_FIND_ROOT_PATH="/opt/deps/eigen;${DEPS_ANDROID}"
)

fetch() {
    local url="$1" sha256="$2" out="$3"
    curl -fsSL -o "${out}" "${url}"
    echo "${sha256}  ${out}" | sha256sum -c -
}

fetch "https://gitlab.com/libeigen/eigen/-/archive/${EIGEN_VERSION}/eigen-${EIGEN_VERSION}.tar.gz" \
    "${EIGEN_SHA256}" "${src}/eigen.tar.gz"
tar -xzf "${src}/eigen.tar.gz" -C "${src}"
cmake -S "${src}/eigen-${EIGEN_VERSION}" -B "${src}/eigen-build" -G Ninja \
    -DCMAKE_INSTALL_PREFIX=/opt/deps/eigen -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF
cmake --install "${src}/eigen-build"

boost_dir="boost_${BOOST_VERSION//./_}"
fetch "https://archives.boost.io/release/${BOOST_VERSION}/source/${boost_dir}.tar.gz" \
    "${BOOST_SHA256}" "${src}/boost.tar.gz"
mkdir -p /opt/deps/boost/include
tar -xzf "${src}/boost.tar.gz" -C /opt/deps/boost/include --strip-components=1 "${boost_dir}/boost"

fetch "https://github.com/ceres-solver/ceres-solver/archive/refs/tags/${CERES_VERSION}.tar.gz" \
    "${CERES_SHA256}" "${src}/ceres.tar.gz"
tar -xzf "${src}/ceres.tar.gz" -C "${src}"
# EIGENSPARSE: the pose graph uses SPARSE_NORMAL_CHOLESKY, and Eigen is the
# only sparse backend without SuiteSparse/CXSparse. MINIGLOG_MAX_LOG_LEVEL -1
# keeps warnings and errors but drops the per-iteration solver log, which
# costs real time on the phone.
ceres_flags=(
    -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    -DMINIGLOG=ON -DMINIGLOG_MAX_LOG_LEVEL=-1 -DGFLAGS=OFF -DSUITESPARSE=OFF -DCXSPARSE=OFF -DLAPACK=OFF -DEIGENSPARSE=ON
    -DUSE_CUDA=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DBUILD_BENCHMARKS=OFF -DBUILD_DOCUMENTATION=OFF
    -DPROVIDE_UNINSTALL_TARGET=OFF -DEigen3_DIR=/opt/deps/eigen/share/eigen3/cmake
)
cmake -S "${src}/ceres-solver-${CERES_VERSION}" -B "${src}/ceres-host" "${ceres_flags[@]}" \
    -DCMAKE_INSTALL_PREFIX="${DEPS_HOST}"
cmake --build "${src}/ceres-host" -j "${jobs}"
cmake --install "${src}/ceres-host"
cmake -S "${src}/ceres-solver-${CERES_VERSION}" -B "${src}/ceres-android" "${ceres_flags[@]}" \
    "${android_flags[@]}" -DCMAKE_INSTALL_PREFIX="${DEPS_ANDROID}"
cmake --build "${src}/ceres-android" -j "${jobs}"
cmake --install "${src}/ceres-android"

fetch "https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz" \
    "${OPENCV_SHA256}" "${src}/opencv.tar.gz"
tar -xzf "${src}/opencv.tar.gz" -C "${src}"
cmake -S "${src}/opencv-${OPENCV_VERSION}" -B "${src}/opencv-host" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${DEPS_HOST}" \
    -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_LIST=core,imgproc,video,calib3d,features2d,flann,imgcodecs \
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCS=OFF \
    -DBUILD_opencv_apps=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF \
    -DBUILD_ZLIB=ON -DBUILD_PNG=ON -DBUILD_JPEG=ON \
    -DWITH_PNG=ON -DWITH_JPEG=ON -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF \
    -DWITH_OPENEXR=OFF -DWITH_AVIF=OFF -DWITH_IMGCODEC_GIF=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF \
    -DWITH_OPENCL=OFF -DWITH_TBB=OFF -DWITH_OPENMP=OFF -DWITH_EIGEN=OFF -DWITH_LAPACK=OFF \
    -DWITH_PROTOBUF=OFF -DWITH_ADE=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_V4L=OFF \
    -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_VA=OFF -DWITH_1394=OFF
cmake --build "${src}/opencv-host" -j "${jobs}"
cmake --install "${src}/opencv-host"

fetch "https://github.com/opencv/opencv/releases/download/${OPENCV_VERSION}/opencv-${OPENCV_VERSION}-android-sdk.zip" \
    "${OPENCV_ANDROID_SHA256}" "${src}/opencv-android.zip"
unzip -q "${src}/opencv-android.zip" 'OpenCV-android-sdk/sdk/native/*' -d "${src}"
native="${src}/OpenCV-android-sdk/sdk/native"
for abi_dir in "${native}"/jni/abi-* "${native}"/libs/* "${native}"/staticlibs/* "${native}"/3rdparty/libs/*; do
    if [[ "$(basename "${abi_dir}")" != "arm64-v8a" && "$(basename "${abi_dir}")" != "abi-arm64-v8a" ]]; then
        rm -rf "${abi_dir}"
    fi
done
# OpenCVConfig.cmake finds the libraries relative to this sdk/native layout.
mkdir -p "${DEPS_ANDROID}/opencv/sdk"
mv "${native}" "${DEPS_ANDROID}/opencv/sdk/native"

rm -rf "${src}"
