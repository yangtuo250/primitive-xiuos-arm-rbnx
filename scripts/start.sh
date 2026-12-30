#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
PYTHON="${RBNX_PYTHON:-$PKG/rbnx-build/venv/bin/python}"
if [[ "$PYTHON" != */* ]]; then
  PYTHON="$(command -v "$PYTHON" || true)"
fi
if [[ ! -x "$PYTHON" ]]; then
  PYTHON="${XIOS_PYTHON:-$(command -v python3.12 || command -v python3.11 || command -v python3 || true)}"
fi
[[ -n "$PYTHON" && -x "$PYTHON" ]] || {
  echo "[XiUOS] Python 3.10+ is required" >&2
  exit 1
}

SDK_RUNTIME="$PKG/rbnx-build/xs_sdk"
export PYTHONPATH="$PKG/rbnx-build/codegen/proto_gen:$SDK_RUNTIME/python:$PKG${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$SDK_RUNTIME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
: "${ROBONIX_PROVIDER_BIND_HOST:=127.0.0.1}"
: "${ROBONIX_ADVERTISE_HOST:=127.0.0.1}"
export ROBONIX_PROVIDER_BIND_HOST ROBONIX_ADVERTISE_HOST
unset PYTHONHOME

cd "$PKG"
exec "$PYTHON" -m xiuos_arm.main
