#!/bin/sh
# Builds docker/bin/{stereo_euroc,stereo_kitti,rgbd_tum} from copies of the authors' examples with two changes:
#   1. the viewer argument of ORB_SLAM2::System is false instead of true;
#   2. two more lines of output: frames whose tracking took longer than the camera period, and the time of the loop.
# The library and the authors' own example programs stay as they are.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$ROOT/docker/bin"
for SOURCE in Stereo/stereo_euroc Stereo/stereo_kitti RGB-D/rgbd_tum; do
    NAME=$(basename "$SOURCE")
    COPY="$ROOT/docker/bin/$NAME.cc"
    sed -e '/ORB_SLAM2::System SLAM(/s/,true);/,false);/' \
        -e 's|^    // Main loop|    int nLate = 0; const std::chrono::steady_clock::time_point tLoop = std::chrono::steady_clock::now();\n&|' \
        -e 's|^        if(ttrack<T)|        if(ttrack>=T) nLate++;\n&|' \
        -e 's|^    // Stop all threads|    cout << "late frames: " << nLate << endl << "loop time: " << std::chrono::duration<double>(std::chrono::steady_clock::now()-tLoop).count() << endl;\n&|' \
        "$ROOT/Examples/$SOURCE.cc" > "$COPY"
    test "$(grep -c 'false);' "$COPY")" -eq 1
    test "$(grep -c 'nLate' "$COPY")" -eq 3
    # Same flags as CMakeLists.txt in Release mode.
    g++ -std=c++11 -DCOMPILEDWITHC11 -Wall -O3 -march=native -DNDEBUG -I"$ROOT" -I"$ROOT/include" -I/usr/include/eigen3 \
        "$COPY" -o "$ROOT/docker/bin/$NAME" -L"$ROOT/lib" -lORB_SLAM2 \
        -L"$ROOT/Thirdparty/DBoW2/lib" -lDBoW2 -L"$ROOT/Thirdparty/g2o/lib" -lg2o -lpangolin \
        $(pkg-config --libs opencv) -lGL -lGLEW -lpthread \
        -Wl,-rpath,"$ROOT/lib:$ROOT/Thirdparty/DBoW2/lib:$ROOT/Thirdparty/g2o/lib:/usr/local/lib"
done
