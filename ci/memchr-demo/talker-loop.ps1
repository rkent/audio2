# Start ROS 2's demo talker many times with a parameters file, and report any start that crashes.
# rclcpp::init copies the path after --params-file with rcutils_strdup, which crashes when the C
# runtime's memchr(str, '\0', SIZE_MAX) misses the NUL. Run it in a shell with ROS 2 set up:
#   pwsh -File ci\memchr-demo\talker-loop.ps1 C:\pixi_ws\ros2-windows 50
# Exits 1 if any start crashed.
param(
  [Parameter(Mandatory)] [string] $Ros2Dir,
  [int] $Runs = 50
)

$talker = Join-Path $Ros2Dir 'lib\demo_nodes_cpp\talker.exe'
if (-not (Test-Path $talker)) { Write-Output "No $talker"; exit 2 }
$params = Join-Path $env:TEMP 'talker-loop-params.yaml'
@'
/**:
  ros__parameters:
    unused: 1
'@ | Set-Content -Path $params

$crashes = 0
foreach ($run in 1..$Runs) {
  $p = Start-Process $talker -NoNewWindow -PassThru -RedirectStandardOutput "$env:TEMP\talker-$run.txt" `
    -ArgumentList '--ros-args', '--params-file', "`"$params`"", '-r', "__node:=talker_$run"
  if ($p.WaitForExit(2000)) {
    # A talker exits only if something went wrong, in the 2 s
    $code = $p.ExitCode
    Write-Output ("run {0}: exited with {1} (0x{2:X8})" -f $run, $code, $code)
    $crashes++
  } else {
    Stop-Process -Id $p.Id -Force
    Write-Output "run ${run}: ok"
  }
}
Write-Output "$crashes of $Runs starts of the talker with --params-file exited at once"
if ($crashes) { exit 1 }
exit 0
