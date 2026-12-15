@echo off
setlocal EnableExtensions DisableDelayedExpansion
if not exist "%~dp0.venv\Scripts\python.exe" (
  echo Install MILLI using .\install.cmd first. 1>&2
  exit /b 1
)
set "PYTHONHOME="
set "PYTHONPATH=%~dp0;%~dp0runner;%~dp0link"
set "PYTHONOPTIMIZE="
set "PYTHONNOUSERSITE=1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set "MILLI_ROOT="
set "OMP_NUM_THREADS=1"
set "OPENBLAS_NUM_THREADS=1"
set "MKL_NUM_THREADS=1"
set "PATH=%~dp0.venv\Scripts;%PATH%"
"%~dp0.venv\Scripts\python.exe" -B "%~dp0tools\windows_cli.py" %*
exit /b %ERRORLEVEL%
