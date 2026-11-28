param([switch]$AutoConnect)
$ErrorActionPreference = 'Stop'
$workspace = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../../..'))
$viewer = Join-Path $workspace 'tools_downloads/SEGGER/JLinkPortable/JLinkRTTViewer.exe'
if (!(Test-Path -LiteralPath $viewer)) { throw "RTT Viewer not found: $viewer" }
$viewerArgs = @('--device','STM32F407IG','--interface','swd','--speed','1000','--connection','usb','--rttrange','"20000000 20000"')
if ($AutoConnect) { $viewerArgs += '--autoconnect' }
Start-Process -FilePath $viewer -ArgumentList $viewerArgs
