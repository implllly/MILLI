#!/usr/bin/env bash
# MuJoCo 3.16 has a universal macOS library but no Intel Python wheel on PyPI.
# Run via install.sh, with an isolated Python 3.10 as the first argument.
set -euo pipefail
py="$1"
[[ "$(uname -s)/$(uname -m)" == Darwin/x86_64 ]] || exit 2
if "$py" -c 'import importlib.metadata as m; assert m.version("mujoco") == "3.16.0"' 2>/dev/null; then
  exit 0
fi
out="$PWD/.venv/milli-wheels"
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/milli-intel.XXXXXXXX")
mounted=0
finish() {
  if [[ "$mounted" == 1 ]]; then
    hdiutil detach "$tmp/sdk" -quiet || { echo "Could not detach $tmp/sdk" >&2; return 1; }
  fi
  if [[ -d "$tmp" && "$tmp" == */milli-intel.* ]]; then rm -rf -- "$tmp"; fi
}
trap finish EXIT
# The Intel binding is built from the same pinned sources below. Its hash is
# checked before pip sees it. A failed integrity check always stops the install.
wheel_name=mujoco-3.16.0-cp310-cp310-macosx_11_0_x86_64.whl
wheel_sha=e2d66a43f224037658250643a9b038667f6809641895e1019c8dc76943cbe2db
install_wheel() {
  if command -v uv >/dev/null; then
    uv pip install --python "$py" --no-deps "$1"
  else
    "$py" -m pip install --no-deps "$1"
  fi
}
if [[ "${MILLI_MUJOCO_SOURCE:-0}" != 1 ]]; then
  if [[ -n "${MILLI_INTEL_WHEEL:-}" ]]; then
    cp "$MILLI_INTEL_WHEEL" "$tmp/$wheel_name"
  elif curl --fail --location --retry 2 --connect-timeout 12 --max-time 120 \
       --silent --show-error --proto '=https' --proto-redir '=https' \
       -o "$tmp/$wheel_name.part" \
       "https://github.com/milli-project/MILLI/releases/download/v1.2.0/$wheel_name"; then
    mv "$tmp/$wheel_name.part" "$tmp/$wheel_name"
  else
    echo 'Intel wheel unavailable. Trying the verified MuJoCo sources.' >&2
  fi
  if [[ -f "$tmp/$wheel_name" ]]; then
    printf '%s  %s\n' "$wheel_sha" "$tmp/$wheel_name" | shasum -a 256 -c -
    echo 'Installing the verified MILLI build of MuJoCo 3.16.0 for Intel Mac.'
    install_wheel "$tmp/$wheel_name"
    exit 0
  fi
fi
fetch() {
  curl --fail --location --retry 3 --proto '=https' --proto-redir '=https' -o "$1" "$2"
  printf '%s  %s\n' "$3" "$1" | shasum -a 256 -c -
}
echo 'Building native Intel Mac bindings for MuJoCo 3.16.0.'
fetch "$tmp/mj.dmg" \
  https://github.com/google-deepmind/mujoco/releases/download/3.16.0/mujoco-3.16.0-macos-universal2.dmg \
  e31ab79c0a5e4280649329f9812b6a402f3c3e416cee04f2f658e5ee26a4d85f
fetch "$tmp/mujoco-3.16.0.tar.gz" \
  https://files.pythonhosted.org/packages/9d/17/5ad265178d0b0f2c40e35b841f2f0d11fe32eed299ba0aafc91317603a67/mujoco-3.16.0.tar.gz \
  76a5e87f89c68e6616519914cd8ac06dc0b60cd9108ef4aef92e3e506f59dc53
mkdir -p "$tmp/sdk" "$tmp/plugins"
hdiutil attach -quiet -nobrowse -readonly -mountpoint "$tmp/sdk" "$tmp/mj.dmg"
mounted=1
framework=$(find "$tmp/sdk" -type d -name mujoco.framework -print -quit)
if [[ -z "$framework" ]]; then
  echo 'MuJoCo framework not found in the verified disk image.' >&2
  exit 1
fi
lib="$framework/Versions/A/libmujoco.3.16.0.dylib"
lipo "$lib" -verify_arch x86_64
# Do not place the mounted app itself on the import path.
export MUJOCO_PATH="$(dirname "$framework")"
plugins=$(find "$tmp/sdk" -type d -name mujoco_plugin -print -quit)
export MUJOCO_PLUGIN_PATH="${plugins:-$tmp/plugins}"
# The upstream post-build step adds @loader_path. Never carry the temporary
# SDK mount in the wheel's runtime search paths.
export MUJOCO_CMAKE_ARGS="-DCMAKE_INTERPROCEDURAL_OPTIMIZATION:BOOL=OFF -DCMAKE_OSX_ARCHITECTURES=x86_64 -DCMAKE_SKIP_BUILD_RPATH:BOOL=ON"
export ARCHFLAGS="-arch x86_64" MACOSX_DEPLOYMENT_TARGET=11.0
deps=(pip==25.3 setuptools==80.9.0 wheel==0.45.1 cmake==3.31.10)
if command -v uv >/dev/null; then
  uv venv --python "$py" "$tmp/build"
  uv pip install --python "$tmp/build/bin/python" --only-binary=:all: "${deps[@]}"
else
  "$py" -m venv "$tmp/build"
  "$tmp/build/bin/python" -m pip install --only-binary=:all: "${deps[@]}"
fi
export PATH="$tmp/build/bin:$PATH"
"$tmp/build/bin/python" -m pip wheel --no-build-isolation --no-deps --no-cache-dir \
  --wheel-dir "$out" "$tmp/mujoco-3.16.0.tar.gz"
wheel=("$out"/mujoco-3.16.0-cp310-cp310-macosx_*_x86_64.whl)
[[ "${#wheel[@]}" == 1 && -f "${wheel[0]}" ]]
hdiutil detach "$tmp/sdk" -quiet
mounted=0
"$py" - "${wheel[0]}" "$tmp/sdk" <<'CHECK'
import os
import sys
import zipfile

with zipfile.ZipFile(sys.argv[1]) as z:
    for name in z.namelist():
        if name.endswith(('.so', '.dylib')) and os.fsencode(sys.argv[2]) in z.read(name):
            raise SystemExit(f'Unexpected SDK link in {name}')
CHECK
install_wheel "${wheel[0]}"
