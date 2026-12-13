#!/bin/bash
# Builds the macOS source-only dependencies of rtabmap (not available, or not
# usable, from Homebrew) with the patches in
# .github/actions/install-macos-source-deps/patches.
#
# Used by:
#   - .github/actions/install-macos-source-deps (CI): one dependency per call,
#     staged with --stage so each one can be cached separately;
#   - outside CI (e.g. provisioning a macOS machine or VM): without --stage,
#     installs directly into /usr/local.
#
# Usage: macos-source-deps.sh [options] <dep>...
#   deps (build in this order): gtsam pointmatcher orbbec depthai opengv g2o
#   --stage DIR        install with DESTDIR=DIR (files end up in DIR/usr/local)
#                      instead of installing into /usr/local (sudo if needed)
#   --build-type TYPE  CMake build type (default: Release)
#   --jobs N           parallel build jobs (default: number of logical CPUs)
#   --src DIR          where sources are cloned (default: $RUNNER_TEMP/src-deps
#                      or $TMPDIR/src-deps)
# Env: PATCHES_DIR (default: the action's patches next to this script),
#      PYTHON (python used for depthai's pinned CMake 3.x, default: python3)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PATCHES="${PATCHES_DIR:-$SCRIPT_DIR/../actions/install-macos-source-deps/patches}"
BUILD_TYPE=Release
JOBS=$(sysctl -n hw.logicalcpu 2>/dev/null || getconf _NPROCESSORS_ONLN)
STAGE=""
SRC_ROOT="${RUNNER_TEMP:-${TMPDIR:-/tmp}}/src-deps"
PYTHON="${PYTHON:-python3}"
DEPS=()

usage() { sed -n '2,/^set -euo/p' "$0" | sed -e '$d' -e 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --stage)      STAGE="$2"; shift 2 ;;
    --build-type) BUILD_TYPE="$2"; shift 2 ;;
    --jobs)       JOBS="$2"; shift 2 ;;
    --src)        SRC_ROOT="$2"; shift 2 ;;
    -h|--help)    usage 0 ;;
    -*)           echo "unknown option: $1" >&2; usage 1 ;;
    *)            DEPS+=("$1"); shift ;;
  esac
done
[[ ${#DEPS[@]} -gt 0 ]] || usage 1
[[ -d "$PATCHES" ]] || { echo "patches directory not found: $PATCHES" >&2; exit 1; }
PATCHES="$(cd "$PATCHES" && pwd)"

if [[ -n "$STAGE" ]]; then
  mkdir -p "$STAGE"
  STAGE="$(cd "$STAGE" && pwd)"
  PREFIX_PATH="$STAGE/usr/local"   # deps built earlier in the same unit (libnabo)
else
  PREFIX_PATH=/usr/local
fi
SUDO=""
if [[ -z "$STAGE" && ! -w /usr/local ]]; then SUDO=sudo; fi

# install <cmake> [args...]: stage with DESTDIR or install into /usr/local
install_build() {
  if [[ -n "$STAGE" ]]; then
    DESTDIR="$STAGE" "$@" --install build
  else
    $SUDO "$@" --install build
  fi
}

# retry <cmd>...: network commands (anonymous git clones from GitHub can be
# refused under load: "could not read Username"); git clone removes its
# partial directory on failure, so the command can simply be run again.
export GIT_TERMINAL_PROMPT=0
retry() {
  local i
  for i in 1 2 3 4; do
    "$@" && return 0
    [[ $i -lt 4 ]] || break
    echo "::warning::'$*' failed (attempt $i/4), retrying in $((i * 30)) s" >&2
    sleep $((i * 30))
  done
  return 1
}

fresh_src() {
  rm -rf "$SRC_ROOT/$1"
  mkdir -p "$SRC_ROOT/$1"
  echo "$SRC_ROOT/$1"
}

# ----------------------------- GTSAM -----------------------------
build_gtsam() {
  local src; src=$(fresh_src gtsam)
  retry git clone --depth 1 --branch 4.2.1 https://github.com/borglab/gtsam.git "$src/gtsam"
  cd "$src/gtsam"
  git apply "$PATCHES/gtsam-4.2.1-eigen5.patch"
  cmake -B build \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
    -DGTSAM_WITH_TBB=OFF \
    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
    -DGTSAM_BUILD_TESTS=OFF \
    -DGTSAM_BUILD_UNSTABLE=OFF \
    -DGTSAM_USE_SYSTEM_EIGEN=ON \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5
  cmake --build build -j"$JOBS"
  install_build cmake
}

# ----------------- libnabo + libpointmatcher --------------------
# Built together: libpointmatcher depends on libnabo, so keeping them in one
# unit keeps the build order internal (lpm finds libnabo in the unit's prefix).
build_pointmatcher() {
  local src; src=$(fresh_src pointmatcher)
  retry git clone --depth 1 --branch 1.1.2 https://github.com/ethz-asl/libnabo.git "$src/libnabo"
  cd "$src/libnabo"
  git apply "$PATCHES/libnabo-1.1.2.patch"
  cmake -B build -DCMAKE_BUILD_TYPE="$BUILD_TYPE"
  cmake --build build -j"$JOBS"
  install_build cmake
  retry git clone --depth 1 --branch 1.4.4 https://github.com/ethz-asl/libpointmatcher.git "$src/libpointmatcher"
  cd "$src/libpointmatcher"
  git apply "$PATCHES/libpointmatcher-1.4.4-boost.patch"
  cmake -B build -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DCMAKE_PREFIX_PATH="$PREFIX_PATH" \
    -DBUILD_EVALUATIONS=OFF -DBUILD_EXAMPLES=OFF
  cmake --build build -j"$JOBS"
  install_build cmake
}

# ----------------------------- OrbbecSDK ------------------------
build_orbbec() {
  local src; src=$(fresh_src orbbec)
  retry git clone --depth 1 --branch v2.8.7 https://github.com/orbbec/OrbbecSDK_v2.git "$src/OrbbecSDK_v2"
  cd "$src/OrbbecSDK_v2"
  git apply "$PATCHES/orbbecsdk-2.8.7-cmake-config-install.patch"
  # OrbbecSDK defaults its install prefix to /opt/OrbbecSDK; force /usr/local
  # so it is installed (or staged under usr/local) like the other deps.
  cmake -B build -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DOB_BUILD_DOCS=OFF -DOB_BUILD_EXAMPLES=OFF -DOB_BUILD_TOOLS=OFF -DOB_INSTALL_EXAMPLES_SOURCE=OFF
  cmake --build build -j"$JOBS"
  install_build cmake
}

# ----------------------------- depthai --------------------------
build_depthai() {
  local src; src=$(fresh_src depthai)
  # depthai 2.32.0 (Hunter-based; v2 does NOT use vcpkg/CMake presets)
  retry git clone --depth 1 --branch v2.32.0 https://github.com/luxonis/depthai-core.git "$src/depthai-core"
  cd "$src/depthai-core"
  retry git submodule update --init --recursive
  # Route zlib to Homebrew: Hunter's pinned zlib fork has a classic
  # TARGET_OS_MAC fdopen block that won't compile against the modern macOS SDK.
  git apply "$PATCHES/depthai-2.32.0-hunter-macos.patch"
  # v2 and its old Hunter deps declare cmake_minimum_required < 3.5, which
  # CMake 4.x rejects, and CMAKE_POLICY_VERSION_MINIMUM does not propagate into
  # Hunter's sub-builds. Use a pinned CMake 3.x just for depthai (Hunter reuses
  # the same cmake binary for its dependency sub-builds).
  "$PYTHON" -m venv "$src/cmake3-venv"
  "$src/cmake3-venv/bin/pip" install -q "cmake==3.31.6"
  local CMAKE3="$src/cmake3-venv/bin/cmake"
  # DEPTHAI_ENABLE_CURL=OFF: Hunter's CURL drags in the broken zlib and also
  # fails to configure on this toolchain; rtabmap doesn't need depthai's CURL.
  # depthai-core defaults its install prefix to <build>/install; force /usr/local.
  "$CMAKE3" -B build \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DBUILD_SHARED_LIBS=ON \
    -DDEPTHAI_ENABLE_CURL=OFF \
    -DDEPTHAI_BUILD_TESTS=OFF \
    -DDEPTHAI_BUILD_EXAMPLES=OFF \
    -DDEPTHAI_OPENCV_SUPPORT=OFF \
    -DCMAKE_PREFIX_PATH="$(brew --prefix zlib)"
  "$CMAKE3" --build build -j"$JOBS"
  install_build "$CMAKE3"
}

# ----------------------------- opengv ---------------------------
build_opengv() {
  local src; src=$(fresh_src opengv)
  # opengv pins a commit (not a tag), so clone then checkout.
  retry git clone https://github.com/laurentkneip/opengv.git "$src/opengv"
  cd "$src/opengv"
  git checkout 91f4b19c73450833a40e463ad3648aae80b3a7f3
  # Disable the -march=native/armv7-a/armv8-a flags so it builds portably on
  # both Intel and Apple Silicon.
  git apply "$PATCHES/opengv-91f4b19c-macos.patch"
  # CMAKE_POLICY_VERSION_MINIMUM=3.5: opengv declares an ancient
  # cmake_minimum_required that modern CMake rejects. EIGEN_INCLUDE_DIR points
  # opengv's bundled FindEigen at Homebrew's eigen (covers /opt/homebrew on arm64).
  cmake -B build \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DBUILD_TESTS=OFF \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -DEIGEN_INCLUDE_DIR="$(brew --prefix eigen)/include/eigen3"
  cmake --build build -j"$JOBS"
  install_build cmake
}

# ----------------------------- g2o ------------------------------
build_g2o() {
  local src; src=$(fresh_src g2o)
  # g2o pins a commit (not a tag), so clone then checkout.
  retry git clone https://github.com/RainerKuemmerle/g2o.git "$src/g2o"
  cd "$src/g2o"
  git checkout 67cbe15c998737ac6705d3cd18201a72be0d073d
  # Homebrew's libomp is keg-only and g2o does not propagate OpenMP's
  # include/lib dirs, so with Apple clang <omp.h> isn't found and libomp isn't
  # linked; add its include (-I) and lib (-L -lomp) explicitly.
  local LIBOMP; LIBOMP=$(brew --prefix libomp)
  cmake -B build \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DCMAKE_INSTALL_PREFIX=/usr/local \
    -DCMAKE_PREFIX_PATH="$LIBOMP" \
    -DCMAKE_C_FLAGS="-I$LIBOMP/include" \
    -DCMAKE_CXX_FLAGS="-I$LIBOMP/include" \
    -DCMAKE_EXE_LINKER_FLAGS="-L$LIBOMP/lib -lomp" \
    -DCMAKE_SHARED_LINKER_FLAGS="-L$LIBOMP/lib -lomp" \
    -DG2O_BUILD_APPS=OFF \
    -DG2O_BUILD_EXAMPLES=OFF \
    -DG2O_USE_OPENMP=ON \
    -DG2O_USE_OPENGL=OFF
  cmake --build build -j"$JOBS"
  install_build cmake
}

for dep in "${DEPS[@]}"; do
  case "$dep" in
    gtsam|pointmatcher|orbbec|depthai|opengv|g2o) ;;
    *) echo "unknown dependency: $dep" >&2; usage 1 ;;
  esac
done

if [[ -n "$STAGE" ]]; then DEST="staged in $STAGE"; else DEST="installed into /usr/local"; fi
for dep in "${DEPS[@]}"; do
  echo "==> Building $dep ($BUILD_TYPE, -j$JOBS, $DEST)"
  start=$SECONDS
  ( "build_$dep" )
  echo "==> $dep built in $(( (SECONDS - start) / 60 )) min"
done
