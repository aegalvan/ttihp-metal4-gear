param(
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ExtcapSrc = Join-Path $ScriptDir "metal4_extcap.py"
$LuaSrc    = Join-Path $ScriptDir "metal4_uav.lua"

if (-not (Test-Path $ExtcapSrc)) { throw "Missing $ExtcapSrc" }
if (-not (Test-Path $LuaSrc))    { throw "Missing $LuaSrc" }

$WsBase    = Join-Path $env:APPDATA "Wireshark"
$ExtcapDir = Join-Path $WsBase "extcap"
$PluginDir = Join-Path $WsBase "plugins"

$BatDst = Join-Path $ExtcapDir "metal4_extcap.bat"
$LuaDst = Join-Path $PluginDir "metal4_uav.lua"

$BatContent = "@echo off`r`npy -3 `"$ExtcapSrc`" %*`r`n"

if ($DryRun) {
    Write-Host "[DryRun] Would create: $ExtcapDir"
    Write-Host "[DryRun] Would create: $PluginDir"
    Write-Host "[DryRun] Would write : $BatDst"
    Write-Host $BatContent
    Write-Host "[DryRun] Would copy  : $LuaSrc -> $LuaDst"
    exit 0
}

New-Item -ItemType Directory -Force -Path $ExtcapDir | Out-Null
New-Item -ItemType Directory -Force -Path $PluginDir | Out-Null

Set-Content -Path $BatDst -Value $BatContent -Encoding ASCII -NoNewline
Copy-Item -Path $LuaSrc -Destination $LuaDst -Force

Write-Host "Installed Metal Gear extcap : $BatDst"
Write-Host "Installed Metal Gear Lua    : $LuaDst"
Write-Host "Restart Wireshark (or press Ctrl+Shift+L) to reload plugins & extcap interfaces."
