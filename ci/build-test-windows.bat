@echo off
rem Build and test audio2 on Windows, as the CI workflow does, in the environment wini3 uses
rem (its dev_env.bat): a pixi environment, Visual Studio's x64 tools, and a ROS 2 binary
rem release. Run it from the colcon workspace (the directory that holds src\), giving the pixi
rem project directory, the ROS 2 directory and, if not Visual Studio's, the CMake generator:
rem   src\audio2\ci\build-test-windows.bat C:\pixi_ws C:\pixi_ws\ros2-windows
rem   src\audio2\ci\build-test-windows.bat C:\pixi_ws C:\pixi_ws\ros2-windows Ninja
rem The ROS 2 release's Python tools, such as the ament linters, start Python from
rem C:\pixi_ws\.pixi\envs\default, so the pixi project must be C:\pixi_ws, as the ROS 2 install
rem instructions have it. Fails if the build or any test fails.
setlocal
set "PIXI_DIR=%~1"
set "ROS2_DIR=%~2"
set "GENERATOR=%~3"
if "%ROS2_DIR%"=="" (echo Give the pixi project directory and the ROS 2 directory & exit /b 2)

pixi shell-hook --manifest-path "%PIXI_DIR%\pixi.toml" -s cmd > "%TEMP%\pixi_hook.bat" || exit /b 1
call "%TEMP%\pixi_hook.bat"
del "%TEMP%\pixi_hook.bat"

rem The newest Visual Studio with the x64 C++ tools
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS_DIR=%%i"
if "%VS_DIR%"=="" (echo No Visual Studio with the x64 C++ tools & exit /b 1)
call "%VS_DIR%\VC\Auxiliary\Build\vcvarsall.bat" x64 || exit /b 1
call "%ROS2_DIR%\setup.bat" || exit /b 1

rem A single-configuration generator such as Ninja builds Release, as colcon does with Visual Studio
if "%GENERATOR%"=="" (
  colcon build || exit /b 1
) else (
  colcon build --cmake-args -G "%GENERATOR%" -DCMAKE_BUILD_TYPE=Release || exit /b 1
)
colcon test || exit /b 1
rem Lists the failures, and exits non-zero if there are any
colcon test-result --verbose || exit /b 1
