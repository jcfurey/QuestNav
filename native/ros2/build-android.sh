#!/usr/bin/env bash
# Cross-compile against unmodified Cyclone DDS 11.0.1; host idlc must be on PATH.
set -eu
src=$(cd "$(dirname "$0")" && pwd)
: "${ANDROID_NDK_ROOT:?Set ANDROID_NDK_ROOT to an Android r27c NDK}"
: "${CYCLONEDDS_SOURCE:?Set CYCLONEDDS_SOURCE to a checkout of Eclipse Cyclone DDS 11.0.1}"
: "${ZENOH_PICO_SOURCE:?Set ZENOH_PICO_SOURCE to a checkout of Eclipse zenoh-pico 1.10.2}"
if [[ $(git -C "$ZENOH_PICO_SOURCE" rev-parse HEAD) != 6a881c21dad1f778d0529eb9f297bea339016526 ]]; then
    echo "Expected zenoh-pico 1.10.2" >&2
    exit 1
fi
build=${1:?Pass a temporary build directory}
mkdir -p "$build"
build=$(cd "$build" && pwd)
if [[ $(git -C "$CYCLONEDDS_SOURCE" rev-parse HEAD) != e54e991f75a3e67f8e628da3171122e36ea5b872 ]]; then
    echo "Expected Cyclone DDS 11.0.1" >&2
    exit 1
fi
args=(-G Ninja "-DCMAKE_TOOLCHAIN_FILE=$ANDROID_NDK_ROOT/build/cmake/android.toolchain.cmake"
    -DANDROID_STL=c++_static -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-32 -DANDROID_SUPPORT_FLEXIBLE_PAGE_SIZES=ON
    -DCMAKE_BUILD_TYPE=Release)
cmake -S "$CYCLONEDDS_SOURCE" -B "$build/cyclone" "${args[@]}" \
    -DCMAKE_INSTALL_PREFIX="$build/install" -DBUILD_SHARED_LIBS=OFF \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF \
    -DBUILD_TESTING=OFF -DENABLE_SSL=NO -DENABLE_SECURITY=NO -DENABLE_ICEORYX=OFF -DENABLE_ICEORYX2=OFF
cmake --build "$build/cyclone" --parallel 8
cmake --install "$build/cyclone"
cmake -S "$src" -B "$build/plugin" "${args[@]}" \
    "-DCMAKE_FIND_ROOT_PATH=${FASTDDS_PREFIX:?Set FASTDDS_PREFIX to the Android Fast DDS installation}" \
    -DCycloneDDS_DIR="$build/install/lib/cmake/CycloneDDS" -DZENOH_PICO_SOURCE="$ZENOH_PICO_SOURCE"
cmake --build "$build/plugin" --parallel "${BUILD_JOBS:-8}"
plugin="$src/../../unity/Assets/Plugins/questnav_ros2/libquestnav_ros2.so"
"$ANDROID_NDK_ROOT/toolchains/llvm/prebuilt/linux-x86_64/bin/llvm-strip" \
    --strip-unneeded -o "$plugin" "$build/plugin/libquestnav_ros2.so"
