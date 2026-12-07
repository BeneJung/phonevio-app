#!/bin/bash
# Builds a small static OpenCV 4.10.0 for the Mac (arm64): only the modules ORB-SLAM3 uses, plus
# imgcodecs for the example programs.
#   scripts/orbslam3_upstream/build_opencv.sh
# Result: <work>/build/macos/opencv/{include,lib}
set -euo pipefail
# Sources and build output live outside the repository, in a path without spaces: OpenCV's
# build does not quote its paths.
WORK=${ORBSLAM3_UPSTREAM_WORK:-$HOME/.orbslam3-upstream}
SRC=$WORK/upstream/opencv-4.10.0
OUT=$WORK/build/macos/opencv
mkdir -p "$WORK/build/macos"
cmake -S "$SRC" -B "$OUT/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$OUT" \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=12.0 \
  -DBUILD_SHARED_LIBS=OFF -DBUILD_LIST=core,imgproc,features2d,flann,calib3d,imgcodecs \
  -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF -DBUILD_DOCS=OFF \
  -DBUILD_JAVA=OFF -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DBUILD_OBJC=OFF \
  -DWITH_JPEG=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF -DWITH_OPENEXR=OFF \
  -DWITH_PNG=ON -DBUILD_PNG=ON -DBUILD_ZLIB=ON -DWITH_IMGCODEC_HDR=OFF -DWITH_IMGCODEC_SUNRASTER=OFF \
  -DWITH_IMGCODEC_PXM=OFF -DWITH_IMGCODEC_PFM=OFF -DWITH_AVIF=OFF \
  -DWITH_OBSENSOR=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_AVFOUNDATION=OFF -DWITH_1394=OFF -DWITH_V4L=OFF \
  -DWITH_OPENCL=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_EIGEN=OFF -DWITH_LAPACK=OFF -DWITH_PROTOBUF=OFF \
  -DWITH_QUIRC=OFF -DWITH_ADE=OFF -DWITH_OPENMP=OFF -DWITH_PTHREADS_PF=ON -DWITH_TBB=OFF \
  -DWITH_QT=OFF -DWITH_GTK=OFF -DWITH_VTK=OFF -DWITH_OPENGL=OFF -DWITH_CAROTENE=ON \
  -DOPENCV_GENERATE_PKGCONFIG=OFF -DCV_TRACE=OFF > "$OUT.configure.log" 2>&1 || { tail -30 "$OUT.configure.log"; exit 1; }
cmake --build "$OUT/build" -j${ORBSLAM3_JOBS:-4} > "$OUT.build.log" 2>&1 || { grep -n "error" "$OUT.build.log" | head -20; exit 1; }
cmake --install "$OUT/build" > /dev/null
echo "OpenCV for the Mac in $OUT"
