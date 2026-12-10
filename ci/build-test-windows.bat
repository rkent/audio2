@echo off
rem Build and test audio2 on Windows, as the CI workflow does, in the environment wini3 uses
rem (its dev_env.bat): a pixi environment from ci\, Visual Studio's x64 tools, and a ROS 2
rem binary release. Run it from the colcon workspace (the directory that holds src\):
rem   src\audio2\ci\build-test-windows.bat windows-modern C:\ros2\ros2-windows
rem Fails if the build or any test fails.
setlocal
set "CI_DIR=%~dp0"
set "ENVIRONMENT=%~1"
set "ROS2_DIR=%~2"
if "%ROS2_DIR%"=="" (echo Give the environment and the ROS 2 directory & exit /b 2)

pixi shell-hook --manifest-path "%CI_DIR%%ENVIRONMENT%\pixi.toml" -s cmd > "%TEMP%\pixi_hook.bat" || exit /b 1
call "%TEMP%\pixi_hook.bat"
del "%TEMP%\pixi_hook.bat"

rem The newest Visual Studio with the x64 C++ tools
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS_DIR=%%i"
if "%VS_DIR%"=="" (echo No Visual Studio with the x64 C++ tools & exit /b 1)
call "%VS_DIR%\VC\Auxiliary\Build\vcvarsall.bat" x64 || exit /b 1
call "%ROS2_DIR%\setup.bat" || exit /b 1

colcon build || exit /b 1
colcon test || exit /b 1
rem Lists the failures, and exits non-zero if there are any
colcon test-result --verbose || exit /b 1
