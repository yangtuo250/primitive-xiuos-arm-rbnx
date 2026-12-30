#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"

resolve_executable() {
  local configured="$1"
  local fallback="$2"
  if [[ -n "$configured" ]]; then
    if [[ -x "$configured" ]]; then
      printf '%s\n' "$configured"
    else
      command -v "$configured" || true
    fi
  else
    command -v "$fallback" || true
  fi
}

RBNX="$(resolve_executable "${RBNX_BIN:-}" rbnx)"
[[ -n "$RBNX" && -x "$RBNX" ]] || {
  echo "[XiUOS] rbnx is required (set RBNX_BIN or add it to PATH)" >&2
  exit 1
}

SDK_ROOT="${XS_SDK_ROOT:-}"
[[ -n "$SDK_ROOT" && -d "$SDK_ROOT" ]] || {
  echo "[XiUOS] set XS_SDK_ROOT to the xs_sdk source tree" >&2
  exit 1
}
SDK_ROOT="$(cd "$SDK_ROOT" && pwd)"
[[ -f "$SDK_ROOT/CMakeLists.txt" ]] || {
  echo "[XiUOS] XS_SDK_ROOT does not contain CMakeLists.txt: $SDK_ROOT" >&2
  exit 1
}

UV="$(resolve_executable "${UV_BIN:-}" uv)"
BOOTSTRAP_PYTHON="${XIOS_PYTHON:-${RBNX_PYTHON:-}}"
if [[ -z "$BOOTSTRAP_PYTHON" ]]; then
  for candidate in python3.12 python3.11 python3; do
    if command -v "$candidate" >/dev/null 2>&1; then
      BOOTSTRAP_PYTHON="$(command -v "$candidate")"
      break
    fi
  done
fi

PYTHON="${RBNX_PYTHON:-$VENV/bin/python}"
if [[ "$PYTHON" != */* ]]; then
  PYTHON="$(command -v "$PYTHON" || true)"
fi
if [[ ! -x "$PYTHON" && -z "${RBNX_PYTHON:-}" ]]; then
  if [[ -n "$UV" ]]; then
    "$UV" venv --python "${XIOS_PYTHON_VERSION:-3.11}" "$VENV"
  else
    [[ -n "$BOOTSTRAP_PYTHON" ]] || {
      echo "[XiUOS] Python 3.10+ or uv is required" >&2
      exit 1
    }
    "$BOOTSTRAP_PYTHON" -m venv "$VENV"
  fi
  PYTHON="$VENV/bin/python"
fi
[[ -n "$PYTHON" && -x "$PYTHON" ]] || {
  echo "[XiUOS] RBNX_PYTHON is not an executable Python interpreter" >&2
  exit 1
}

API_PATH="$("$RBNX" path robonix-api)"
if [[ -n "$UV" ]]; then
  "$UV" pip install --python "$PYTHON" --upgrade pip
  "$UV" pip install --python "$PYTHON" "$API_PATH[codegen]" pybind11
else
  "$PYTHON" -m pip install --upgrade pip
  "$PYTHON" -m pip install "$API_PATH[codegen]" pybind11
fi
PYBIND11_DIR="$("$PYTHON" -m pybind11 --cmakedir)"

cmake -S "$SDK_ROOT" -B "$BUILD/xs_sdk" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DXS_BUILD_PYTHON=ON \
  -DXS_BUILD_APPS=OFF \
  -DXS_BUILD_TOOLS=OFF \
  -DXS_BUILD_DEMOS=OFF \
  -DXS_WITH_URDF_COLLISION=ON \
  -DPython3_EXECUTABLE="$PYTHON" \
  -Dpybind11_DIR="$PYBIND11_DIR"
cmake --build "$BUILD/xs_sdk" --target xs_sdk xs_robot -j"${XS_BUILD_JOBS:-2}"

"$RBNX" validate "$PKG"
"$RBNX" codegen -p "$PKG" --python "$PYTHON"
"$PYTHON" -m compileall -q "$PKG/xiuos_arm"
echo "[XiUOS] build done"
