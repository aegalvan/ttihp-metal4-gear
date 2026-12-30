$ErrorActionPreference = "Stop"

$Host.UI.RawUI.WindowTitle = "Metal Gear 2-Minute Live UAV Demo"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$Launcher  = Join-Path $ScriptDir "launch_live_demo_recording.py"

py -3 "$Launcher" --port COM9 --udp-port 19450 --sample-rate 16000000
