# Attach to running firmware only. No flashing, reset, halt, or resume.
param([string]$OpenOCD = 'openocd', [int]$Port = 9091, [int]$Speed = 1000)
$ErrorActionPreference = 'Stop'
$config = Join-Path $PSScriptRoot 'openocd_dap.cfg'
$rttConfig = Join-Path $PSScriptRoot 'openocd_pid_rtt.cfg'
# Keep quoted Tcl strings in a file: Windows PowerShell 5.1 strips embedded
# quotes when forwarding arguments to native executables.
& $OpenOCD -f $config -c "set PID_RTT_PORT $Port" -c "set PID_RTT_SPEED $Speed" -f $rttConfig
if ($LASTEXITCODE -ne 0) { throw 'OpenOCD RTT failed. Check the probe connection and close any IDE debug session using it.' }
