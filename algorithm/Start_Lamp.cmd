@echo off
setlocal
title RoboMini Lamp - C++ camera viewer
cd /d "%~dp0" || exit /b 1
echo Keep your simulator running. This starts only the camera viewer.
echo First run will compile the C++ code in Ubuntu-24.04.
wsl.exe --distribution Ubuntu-24.04 --cd "%CD%" --exec bash ./run.sh
if errorlevel 1 (
  echo Startup failed. Check the first error above.
  pause
  exit /b 1
)
endlocal
