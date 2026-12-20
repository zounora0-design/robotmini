@echo off
setlocal
title RoboMini Lamp - C++ aim node (task 3)
cd /d "%~dp0" || exit /b 1
echo Keep exactly one simulator instance running. This starts only the C++ aim node.
echo Default mode is 1 (aim without firing).
wsl.exe --distribution Ubuntu-24.04 --cd "%CD%" --exec bash ./run_aim.sh
if errorlevel 1 (
  echo Startup failed. Check the first error above.
  pause
  exit /b 1
)
endlocal
