@echo off
setlocal EnableExtensions DisableDelayedExpansion
if /i "%~1"=="-h" goto help
if /i "%~1"=="--help" goto help
pushd "%~dp0" || exit /b 1
set "PYTHONHOME="
set "PYTHONPATH="
set "PYTHONOPTIMIZE="
set "VIRTUAL_ENV="
set "MILLI_ROOT="
set "PYTHONUTF8=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONNOUSERSITE=1"
set "CUDA_VISIBLE_DEVICES="
set "OMP_NUM_THREADS=1"
set "OPENBLAS_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
if exist ".venv\Scripts\python.exe" goto install
if exist ".venv" (
  echo .venv already exists and is not a Windows environment. Use a clean directory. 1>&2
  goto error
)
where.exe uv.exe >nul 2>nul
if errorlevel 1 goto launcher
uv.exe venv --python 3.10 .venv
if errorlevel 1 goto error
goto install
:launcher
where.exe py.exe >nul 2>nul
if errorlevel 1 goto missing
py.exe -3.10 -m venv .venv
if errorlevel 1 goto missing
:install
".venv\Scripts\python.exe" -B "tools\install_windows.py" %*
if errorlevel 1 goto error
popd
exit /b 0
:missing
echo Install uv or Python 3.10 x64 with the py launcher. Full rendering also needs Python 3.11. 1>&2
echo With WinGet, run: winget install --id astral-sh.uv -e 1>&2
echo Reopen the terminal, then run .\install.cmd again. 1>&2
:error
popd
exit /b 1
:help
echo Usage: .\install.cmd [--physics-only] [--rebuild]
echo Use the Windows release ZIP for prebuilt DLLs. Building from source needs VS 2022 C++ x64.
exit /b 0
