# memchr(SIZE_MAX) demo

Small programs that should show the bug behind the windows-modern CI crashes without audio2.
The workflow `.github/workflows/memchr-demo.yml` runs them all, on demand, on windows-2025 and
windows-2022. They are here for now, and will move to a scratch repository.

In short: rcutils' `rcutils_strdup(str)` calls `rcutils_strndup(str, SIZE_MAX)`, which finds the
string's end with `memchr(str, '\0', SIZE_MAX)`. On the windows-2025 runner, with the Visual C++
runtime from Visual Studio 2026, that memchr sometimes returns NULL. rcutils then copies
`SIZE_MAX` bytes and crashes.

The crash was in `memcpy_avx_no_faststring_amd`: the runtime picks its memchr and memcpy by CPU.
In each CI run, either all the nodes crashed or none did, which suggests that only some runners'
CPUs (perhaps AMD's) are affected. The workflow prints the runner's CPU.

Run them on Windows with the newer runtime, such as a windows-2025 hosted runner or Windows 11
with the latest Visual C++ redistributable. For comparison, run them where the bug was not seen:
wini3 (Visual Studio 2022 runtime), or Linux.

## The three demos

Each one adds one layer on top of the last:

| Demo | What it uses | What it checks |
|---|---|---|
| `memchr_demo.c` | the C runtime only | the memchr call itself |
| `strdup_demo.c` | rcutils | `rcutils_strdup` |
| `talker` loop | ROS 2's demo nodes | the path that crashed audio2's nodes |

## 1. memchr_demo.c: the C runtime only

This program makes the call `memchr(str, '\0', SIZE_MAX)` for many strings, varying:

- the string's alignment;
- its length;
- where it sits relative to a page boundary.

It reports any call that doesn't return the address of the NUL. It never copies anything, so it
doesn't crash.

```
cl /O2 memchr_demo.c
memchr_demo.exe
```

It prints up to 20 `FAIL` lines, then a count. Its exit status is 1 if any call missed the NUL.

## 2. strdup_demo.c: rcutils

This program calls `rcutils_strdup` 300,000 times on fresh heap strings, as rcl does when it
copies the path after `--params-file`. If the bug is in reach, it crashes with 0xC0000005 or
0xC0000374, as the nodes did. Otherwise it prints `all copies right`.

```
call C:\pixi_ws\ros2-windows\setup.bat
cl /O2 strdup_demo.c /I C:\pixi_ws\ros2-windows\include\rcutils ^
  /link /LIBPATH:C:\pixi_ws\ros2-windows\lib rcutils.lib
strdup_demo.exe
echo %ERRORLEVEL%
```

## 3. Any ROS 2 node with --params-file

This is the path that crashed audio2's nodes: rclcpp::init, then rcl, then `rcutils_strdup`.

`params.yaml`:

```yaml
/**:
  ros__parameters:
    unused: 1
```

Start the talker 50 times. A run that crashes does so at once, in rclcpp::init, and its exit
code is printed. A run still going after 2 seconds got past the bug and is stopped. In PowerShell,
after `C:\pixi_ws\ros2-windows\setup.ps1` (or from a `cmd` shell that has called `setup.bat`,
run as `pwsh`):

```powershell
$talker = 'C:\pixi_ws\ros2-windows\lib\demo_nodes_cpp\talker.exe'
1..50 | ForEach-Object {
  $p = Start-Process $talker -NoNewWindow -PassThru `
    -ArgumentList '--ros-args', '--params-file', "$PWD\params.yaml", '-r', "__node:=t$_"
  if ($p.WaitForExit(2000)) { "run ${_}: exited with $($p.ExitCode)" }
  else { Stop-Process $p -Force; "run ${_}: ok" }
}
```

A run that prints 3221225477 or 3221226356 confirms the bug without audio2.

## What has been checked

- `memchr_demo.c` builds with `-Wall -Wextra` and finds no failures on Linux (glibc): 38,829 calls.
- None of the three has been run on Windows yet. The workflow builds and runs them all;
  `talker-loop.ps1` is the loop of section 3.
- `strdup_demo.c` has not been built.
