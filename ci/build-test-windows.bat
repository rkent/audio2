@echo off
rem Build and test audio2 on Windows, as the CI workflow does, in the environment windows-env.bat
rem sets up. Run it from the colcon workspace (the directory that holds src\), giving the pixi
rem project directory, the ROS 2 directory and, if not Visual Studio's, the CMake generator and
rem the build type for it (Release if not given):
rem   src\audio2\ci\build-test-windows.bat C:\pixi_ws C:\pixi_ws\ros2-windows
rem   src\audio2\ci\build-test-windows.bat C:\pixi_ws C:\pixi_ws\ros2-windows Ninja RelWithDebInfo
rem Fails if the build or any test fails.
setlocal
set "GENERATOR=%~3"
set "BUILD_TYPE=%~4"
if "%BUILD_TYPE%"=="" set "BUILD_TYPE=Release"
call "%~dp0windows-env.bat" "%~1" "%~2" || exit /b 1
rem audio2_audio_common needs audio_common_msgs, which the environment does not have
set "SKIP=--packages-skip audio2_audio_common"

rem A single-configuration generator such as Ninja builds BUILD_TYPE; colcon builds Release with
rem Visual Studio
if "%GENERATOR%"=="" (
  colcon build %SKIP% || exit /b 1
) else (
  colcon build %SKIP% --cmake-args -G "%GENERATOR%" "-DCMAKE_BUILD_TYPE=%BUILD_TYPE%" || exit /b 1
)
colcon test %SKIP% || exit /b 1
rem Lists the failures, and exits non-zero if there are any
colcon test-result --verbose || exit /b 1
