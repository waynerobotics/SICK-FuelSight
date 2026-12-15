@echo off
rem Sourced by pixi when the `sim` environment activates (native Windows).
rem
rem Isaac Sim 5.1's Windows wheel bundles ROS 2 Jazzy (and Humble) libraries for its
rem bridge. Kit must find them on PATH before it starts, per NVIDIA's ROS 2 install docs.
rem NVIDIA documents Humble for Windows; set FUELSIGHT_SIM_ROS_DISTRO=humble to fall back.

set "ROS_DISTRO=jazzy"
if not "%FUELSIGHT_SIM_ROS_DISTRO%"=="" set "ROS_DISTRO=%FUELSIGHT_SIM_ROS_DISTRO%"
set "FUELSIGHT_ROS_LIB=%CONDA_PREFIX%\Lib\site-packages\isaacsim\exts\isaacsim.ros2.bridge\%ROS_DISTRO%\lib"
if exist "%FUELSIGHT_ROS_LIB%" set "PATH=%PATH%;%FUELSIGHT_ROS_LIB%"
set "FUELSIGHT_ROS_LIB="
