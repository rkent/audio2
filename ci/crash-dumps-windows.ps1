# Print, for each crash dump in a directory, the exception and the call stack, with cdb, the
# Windows SDK's console debugger. The CI workflow has Windows Error Reporting write a dump of
# every process that crashes during the tests (see enable-crash-dumps-windows.ps1), and runs
# this when a Windows job fails:
#   src\audio2\ci\crash-dumps-windows.ps1 D:\a\_temp\dumps
# Without PDBs, the stack shows audio2's code as offsets from the module's base, or from its
# nearest export; a map file from the linker's /MAP gives the function at each offset. lm lists
# the modules' bases.
param(
  [Parameter(Mandatory)] [string] $DumpDir
)

$cdb = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits\10\Debuggers\x64\cdb.exe'
if (-not (Test-Path $cdb)) {
  Write-Output "No cdb at ${cdb}: the Windows SDK's debugging tools are not installed"
  exit 0
}
$dumps = @(Get-ChildItem -Path $DumpDir -Filter *.dmp -ErrorAction SilentlyContinue)
if ($dumps.Count -eq 0) {
  Write-Output "No crash dumps in $DumpDir"
  exit 0
}

# Microsoft's symbol server for Windows' own DLLs
$symbols = "srv*$env:RUNNER_TEMP\symbols*https://msdl.microsoft.com/download/symbols"
$commands = '.lastevent; .ecxr; r; kn 60; ~*kn 30; lm; q'
foreach ($dump in $dumps) {
  Write-Output "===== $($dump.Name) ====="
  & $cdb -z $dump.FullName -lines -y $symbols -c $commands
}
exit 0
