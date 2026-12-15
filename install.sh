#!/usr/bin/env bash
# A source checkout is self-contained except for compilers, Python and its wheels.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root="$PWD"
full=1
case "${1:-}" in
  --physics-only) full=0 ;;
  --help|-h) echo 'bash install.sh [--physics-only]'; exit 0 ;;
  '') ;;
  *) echo 'Usage: bash install.sh [--physics-only]' >&2; exit 2 ;;
esac
if [[ "$(uname -s)" != Linux || "$(uname -m)" != x86_64 ]]; then
  echo "This Bash installer targets Linux x86-64. On Windows x64 run install.cmd in PowerShell." >&2
  exit 2
fi
for c in gcc g++ sha256sum; do
  command -v "$c" >/dev/null || { echo "Missing $c. Install build-essential and coreutils." >&2; exit 1; }
done
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV MILLI_ROOT PYTHONOPTIMIZE
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 CUDA_VISIBLE_DEVICES=""
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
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
  "$env/bin/python" -c 'import sys; assert sys.version.split()[0].startswith(sys.argv[1]+".")' "$ver"
  if command -v uv >/dev/null; then
    uv pip install --python "$env/bin/python" --only-binary=:all: -r "$list"
  else
    "$env/bin/python" -m pip install --only-binary=:all: -r "$list"
  fi
}
install_env "$root/.venv" 3.10 requirements.txt
export PATH="$root/.venv/bin:$PATH"
if [[ "$full" == 1 ]]; then
  mkdir -p engine/optics
  install_env "$root/engine/optics/cpu" 3.11 requirements-rgb.txt
  engine/optics/cpu/bin/python -c 'import bpy, OpenEXR; print("Blender", bpy.app.version_string)'
fi
echo "Building native observers on CPU"
( cd engine && bash build_cpu.sh )
bash ./milli verify --engine
bash ./milli smoke
echo "Ready. Try bash ./milli tasks or bash ./milli demo runs/first"
