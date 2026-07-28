$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$Python = "D:\Applications\msys2\ucrt64\bin\python3.exe"
$Gui = Join-Path $ProjectRoot "ground_station\gui\gui_monitor.py"
$MatplotlibCache = Join-Path $ProjectRoot ".cache\matplotlib"

if (-not (Test-Path -LiteralPath $Python)) {
    throw "找不到 Python：$Python"
}

if (-not (Test-Path -LiteralPath $Gui)) {
    throw "找不到地面站程式：$Gui"
}

New-Item -ItemType Directory -Force -Path $MatplotlibCache | Out-Null
$env:MPLCONFIGDIR = $MatplotlibCache

Write-Host "[gui] Ground station COM5 @ 460800"
Write-Host "[gui] 關閉 GUI 視窗即可結束程式"

& $Python $Gui
exit $LASTEXITCODE
