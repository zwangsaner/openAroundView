#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mode=${1:-all}
case "$mode" in
    native|linux|android|all|check) ;;
    *) echo "usage: $0 [native|linux|android|all|check]" >&2; exit 2 ;;
esac
: "${FILAMENT_ROOT:?Point FILAMENT_ROOT at the unpacked Linux Filament 1.68 SDK}"
jobs=${OSV_JOBS:-8}
desktop="$PWD/build/osv-v2"
CC=clang CXX=clang++ cmake -S . -B "$desktop" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DOSV_BUILD_AVM=OFF \
    -DOSV_PREPACKED_SCENE="${OSV_PREPACKED_SCENE:-}" \
    -DOSV_COCKPIT_MODEL="${OSV_COCKPIT_MODEL:-xiaomi-yu7}" \
    -DOSV_BUILD_COCKPIT=ON -DFILAMENT_ROOT="$FILAMENT_ROOT"
cmake --build "$desktop" --parallel "$jobs" --target osv_bridge osv_scene
if [[ "$mode" == native ]]; then exit 0; fi

flutter_project() { (cd cockpit && flutter "$@"); }
if [[ "${OSV_OFFLINE:-0}" == 1 ]]; then
    flutter_project pub get --offline
else
    flutter_project pub get
fi
if [[ "$mode" == check ]]; then
    cmake --build "$desktop" --parallel "$jobs"
    ctest --test-dir "$desktop" --output-on-failure
    flutter_project analyze --no-pub
    flutter_project test --no-pub
    exit 0
fi

if [[ "$mode" == linux || "$mode" == all ]]; then
    flutter_project build linux --release --no-pub
    data=cockpit/build/linux/x64/release/bundle/data
    cp "$FILAMENT_ROOT/LICENSE" "$data/Filament-LICENSE"
    if [[ -n "${OSV_LLVM_NOTICE:-}" ]]; then cp "$OSV_LLVM_NOTICE" "$data/LLVM-NOTICE"; fi
fi
if [[ "$mode" == android || "$mode" == all ]]; then
    : "${FILAMENT_ANDROID:?Set FILAMENT_ANDROID to the unpacked Android native SDK}"
    ndk=${ANDROID_NDK_HOME:-"${ANDROID_HOME:?Set ANDROID_HOME}/ndk/28.2.13676358"}
    mobile="$PWD/build/osv-android"
    (
        unset LIBRARY_PATH CMAKE_PREFIX_PATH
        cmake -S src/runtime -B "$mobile" -G Ninja -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_TOOLCHAIN_FILE="$ndk/build/cmake/android.toolchain.cmake" \
            -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-24 -DANDROID_STL=c++_shared \
            -DGLM_INCLUDE_DIR="${GLM_INCLUDE_DIR:-/usr/include}" -DFILAMENT_ROOT="$FILAMENT_ANDROID"
        cmake --build "$mobile" --parallel "$jobs"
    )
    app=cockpit/android/app/src/main
    libs="$app/jniLibs/arm64-v8a"
    mkdir -p "$libs" "$app/assets"
    cp "$mobile/libosv_bridge.so" "$mobile/libosv_showroom.so" \
        "$ndk/toolchains/llvm/prebuilt/linux-x86_64/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so" "$libs"
    cp "$desktop/scene.bin" "$desktop/CREDITS.md" "$app/assets/"
    cp "$FILAMENT_ANDROID/LICENSE" "$app/assets/Filament-LICENSE"
    flutter_project build apk --target-platform android-arm64 --release --no-pub
fi
