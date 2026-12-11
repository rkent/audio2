# Run one of audio2's nodes under cdb, the Windows SDK's console debugger, and print the call
# stack if it crashes. The CI workflow runs this when a Windows job fails, so that a node that
# crashes on startup (exit code 3221225477, an access violation) shows where. Run it from the
# colcon workspace after a build:
#   src\audio2\ci\crash-stack-windows.ps1 C:\pixi_ws C:\pixi_ws\ros2-windows audio2_play_node
param(
  [Parameter(Mandatory)] [string] $PixiDir,
  [Parameter(Mandatory)] [string] $Ros2Dir,
  [string] $Node = 'audio2_play_node',
  [int] $TimeoutSeconds = 120
)

$cdb = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits\10\Debuggers\x64\cdb.exe'
if (-not (Test-Path $cdb)) {
  Write-Output "No cdb at ${cdb}: the Windows SDK's debugging tools are not installed"
  exit 0
}
$exe = Join-Path (Get-Location) "install\audio2_stream\lib\audio2_stream\$Node.exe"
if (-not (Test-Path $exe)) {
  Write-Output "No ${exe}: the build did not get that far"
  exit 0
}

# The environment the tests run in: windows-env.bat's, and the workspace's
$envBat = Join-Path $PSScriptRoot 'windows-env.bat'
$vars = cmd /c "call `"$envBat`" `"$PixiDir`" `"$Ros2Dir`" >nul && call install\setup.bat >nul && set"
foreach ($line in $vars) {
  if ($line -match '^([^=]+)=(.*)$') {
    Set-Item -Path "env:$($Matches[1])" -Value $Matches[2]
  }
}

# Microsoft's symbol server for Windows' own DLLs; the PDBs of audio2's are found through the
# paths written into the binaries. -g runs past the initial breakpoint, so the first prompt is
# the crash, where the commands print the exception, the registers and the stack.
$symbols = "srv*$env:RUNNER_TEMP\symbols*https://msdl.microsoft.com/download/symbols"
$commands = '.lastevent; .ecxr; r; kn 60; q'
$out = Join-Path $env:TEMP "crash-stack-$Node.txt"

# Run it as its integration test does: with a parameters file, and in a domain of its own
$params = Join-Path $env:TEMP "crash-stack-$Node.yaml"
@'
/**:
  ros__parameters:
    device_name: 'null'
    stream_queue_frames: 480
'@ | Set-Content -Path $params
$env:ROS_DOMAIN_ID = '57'
Write-Output "Running $Node under cdb, for at most $TimeoutSeconds s"
$process = Start-Process -FilePath $cdb -NoNewWindow -PassThru -RedirectStandardOutput $out `
  -ArgumentList @('-g', '-lines', '-y', "`"$symbols`"", '-c', "`"$commands`"", "`"$exe`"",
    '--ros-args', '-r', "__node:=crash_stack_$Node", '--params-file', "`"$params`"")
if (-not $process.WaitForExit($TimeoutSeconds * 1000)) {
  Write-Output "$Node did not crash within $TimeoutSeconds s; stopping it"
  Stop-Process -Id $process.Id -Force
  Get-Process -Name $Node -ErrorAction SilentlyContinue | Stop-Process -Force
}
Get-Content $out
exit 0
