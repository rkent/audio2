# Have Windows Error Reporting write a full dump of every process that crashes, to a directory,
# so that a node that crashes during the tests can be looked at afterwards with
# crash-dumps-windows.ps1. Needs an administrator's rights, as a hosted runner has:
#   src\audio2\ci\enable-crash-dumps-windows.ps1 D:\a\_temp\dumps
param(
  [Parameter(Mandatory)] [string] $DumpDir
)

New-Item -ItemType Directory -Force $DumpDir > $null
$key = 'HKLM:\SOFTWARE\Microsoft\Windows\Windows Error Reporting\LocalDumps'
New-Item -Path $key -Force > $null
# DumpType 2 is a full dump; DumpCount, how many to keep
New-ItemProperty -Path $key -Name DumpFolder -PropertyType ExpandString -Value $DumpDir -Force > $null
New-ItemProperty -Path $key -Name DumpType -PropertyType DWord -Value 2 -Force > $null
New-ItemProperty -Path $key -Name DumpCount -PropertyType DWord -Value 30 -Force > $null
# No dialog that waits for an answer when a process crashes
$wer = 'HKLM:\SOFTWARE\Microsoft\Windows\Windows Error Reporting'
New-ItemProperty -Path $wer -Name DontShowUI -PropertyType DWord -Value 1 -Force > $null
Write-Output "Crash dumps go to $DumpDir"
