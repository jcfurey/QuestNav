#!/usr/bin/env bash
# Build pinned Fast DDS dependencies for the Quest ARM64 plugin.
set -eu
: "${ANDROID_NDK_ROOT:?Use the Android r27c NDK}"
: "${FASTDDS_SOURCE:?Use Fast-DDS v3.6.3 with its submodules}"
: "${FOONATHAN_SOURCE:?Use foonathan/memory v0.7-4}"
[[ $(git -C "$FASTDDS_SOURCE" rev-parse HEAD) == 16c31a885b99c966431cf66c6acba14e955141aa ]]
[[ $(git -C "$FOONATHAN_SOURCE" rev-parse HEAD) == 79d054caaa491d9b6ed7cc65a3a84b495578e6c1 ]]
build=$(realpath -m "${1:?Pass a build directory}")
prefix="$build/install"
args=(-G Ninja "-DCMAKE_TOOLCHAIN_FILE=$ANDROID_NDK_ROOT/build/cmake/android.toolchain.cmake"
    -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-32 -DANDROID_STL=c++_static
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DBUILD_SHARED_LIBS=OFF
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON "-DCMAKE_INSTALL_PREFIX=$prefix")
build_one() {
    local name=$1 source=$2
    shift 2
    cmake -S "$source" -B "$build/$name" "${args[@]}" "$@"
    cmake --build "$build/$name" --parallel "${BUILD_JOBS:-8}"
    cmake --install "$build/$name"
}
build_one memory "$FOONATHAN_SOURCE" -DFOONATHAN_MEMORY_BUILD_EXAMPLES=OFF \
    -DFOONATHAN_MEMORY_BUILD_TOOLS=OFF -DFOONATHAN_MEMORY_BUILD_TESTS=OFF
build_one fastcdr "$FASTDDS_SOURCE/thirdparty/fastcdr"
build_one fastdds "$FASTDDS_SOURCE" "-DCMAKE_FIND_ROOT_PATH=$prefix" -DTHIRDPARTY=ON \
    -DTHIRDPARTY_Asio=FORCE -DTHIRDPARTY_TinyXML2=FORCE -DSECURITY=OFF \
    -DSQLITE3_SUPPORT=OFF -DSHM_TRANSPORT_DEFAULT=OFF -DCOMPILE_TOOLS=OFF \
    -DCMAKE_DISABLE_FIND_PACKAGE_OpenSSL=TRUE -DNO_TLS=ON
install -Dm644 "$FASTDDS_SOURCE/thirdparty/nlohmann-json/nlohmann/json.hpp" "$prefix/include/nlohmann/json.hpp"
