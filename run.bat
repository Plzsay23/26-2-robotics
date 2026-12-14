@echo off
REM Run any project script with Isaac Sim 5.1 python + internal ROS 2 Humble (Windows, no WSL).
REM   run.bat sim\run_sim.py --headless
REM   run.bat -m robotics_final.line_follower
REM Use an ASCII path to this folder (e.g. C:\ysj\TA\robotics_final junction). cmd breaks on Korean paths.
set ROOT=%~dp0
if "%ISAACSIM_ROOT%"=="" set ISAACSIM_ROOT=C:\isaacsim
set ROS_DISTRO=humble
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if "%ROS_DOMAIN_ID%"=="" set ROS_DOMAIN_ID=0
set PATH=%PATH%;%ISAACSIM_ROOT%\exts\isaacsim.ros2.bridge\humble\lib
set PYTHONPATH=%ISAACSIM_ROOT%\exts\isaacsim.ros2.bridge\humble\rclpy;%ROOT%ros2_ws\src\robotics_final;%ROOT%sim;%PYTHONPATH%
set PYTHONUTF8=1
call "%ISAACSIM_ROOT%\python.bat" %*
