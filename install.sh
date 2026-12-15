#!/usr/bin/env bash
# Project-local installs only. Works with the Bash shipped by macOS.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root="$(pwd -P)"
full=1
case "${1:-}" in
  --physics-only) full=0 ;;
  --help|-h) echo 'bash install.sh [--physics-only]'; exit 0 ;;
  '') ;;
  *) echo 'Usage: bash install.sh [--physics-only]' >&2; exit 2 ;;
esac
system=$(uname -s)
arch=$(uname -m)
case "$system/$arch" in
  Linux/x86_64) required=(gcc g++ sha256sum) ;;
  Linux/aarch64|Linux/arm64)
    export CC="${CC:-cc}" CXX="${CXX:-c++}"
    required=("$CC" "$CXX") ;;
  Darwin/arm64|Darwin/x86_64)
    required=("${CC:-cc}" "${CXX:-c++}" xcrun)
    if [[ "$(sysctl -in sysctl.proc_translated 2>/dev/null || true)" == 1 ]]; then
      echo 'Open a native Apple Silicon terminal. MuJoCo cannot run under Rosetta.' >&2
      exit 2
    fi
    xcrun --find clang >/dev/null 2>&1 || {
      echo 'Install the Apple Command Line Tools with xcode-select --install.' >&2
      exit 1
    } ;;
  *) echo "Unsupported platform $system/$arch. On Windows x64 run install.cmd." >&2; exit 2 ;;
esac
for c in "${required[@]}"; do
  command -v "$c" >/dev/null || { echo "Missing $c. See docs/platforms.md." >&2; exit 1; }
done
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV MILLI_ROOT PYTHONOPTIMIZE
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 CUDA_VISIBLE_DEVICES=""
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
install_env() {
  local env="$1" ver="$2" list="$3"
  if [[ ! -f "$env/pyvenv.cfg" && ( -e "$env" || -L "$env" ) ]]; then
    echo "Unexpected directory $env. Please use a clean checkout." >&2
    exit 1
  fi
  if [[ ! -x "$env/bin/python" ]]; then
    if command -v uv >/dev/null; then
      uv venv --python "$ver" "$env"
    elif command -v "python$ver" >/dev/null; then
      "python$ver" -m venv "$env"
    else
      echo "Install uv or Python $ver with venv, then rerun this script." >&2
      exit 1
    fi
  fi
  "$env/bin/python" - "$ver" "$arch" <<'PY'
import platform, struct, sys
if (sys.version_info[:2] != tuple(map(int, sys.argv[1].split('.')))
        or platform.machine() != sys.argv[2] or struct.calcsize('P') != 8):
    raise SystemExit('Wrong Python version or CPU architecture. Reinstall in a fresh folder.')
PY
  if [[ "$system/$arch" == Darwin/x86_64 && "$ver" == 3.10 ]]; then
    bash tools/intel_mujoco.sh "$env/bin/python"
  fi
  if command -v uv >/dev/null; then
    uv pip install --python "$env/bin/python" --only-binary=:all: -r "$list"
  else
    "$env/bin/python" -m pip install --only-binary=:all: -r "$list"
  fi
}
echo "MILLI native installation for $system/$arch"
install_env "$root/.venv" 3.10 requirements.txt
export PATH="$root/.venv/bin:$PATH"
echo "Building native observers on CPU"
( cd engine && bash build_cpu.sh )
bash ./milli verify --engine
bash ./milli smoke
if [[ "$full" == 1 ]]; then
  mkdir -p engine/optics
  if [[ "$system" == Linux && "$arch" != x86_64 ]]; then
    "$root/.venv/bin/python" tools/arm_camera.py
  else
    install_env "$root/engine/optics/cpu" 3.11 requirements-rgb.txt
    engine/optics/cpu/bin/python -c 'import bpy, OpenEXR; print("Blender", bpy.app.version_string)'
  fi
fi
echo "Ready. Try bash ./milli tasks or bash ./milli demo runs/first"
