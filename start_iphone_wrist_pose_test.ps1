$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$python = "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe"
$recorder = Join-Path $repoRoot "iphone_wrist\scripts\record_iphone_wrist_pose.py"
$calibration = Join-Path $repoRoot "iphone_wrist\calibration\iphone_to_hand_axes.json"
$sessionName = "iphone_wrist_{0}" -f (Get-Date -Format "yyyyMMdd_HHmmss")

if (-not (Test-Path -LiteralPath $python)) {
    throw "The jinn-dexumi Python executable was not found: $python"
}
if (-not (Test-Path -LiteralPath $recorder)) {
    throw "The iPhone wrist recorder was not found: $recorder"
}
if (-not (Test-Path -LiteralPath $calibration)) {
    throw "The iPhone wrist calibration file was not found: $calibration"
}

Set-Location -LiteralPath $repoRoot

Write-Host "Checking iPhone/Record3D Python dependencies..." -ForegroundColor Cyan
& $python -c "from record3d import Record3DStream; import numpy, pandas, plotly; print('iPhone wrist environment check: OK')"
if ($LASTEXITCODE -ne 0) {
    throw "Dependency check failed."
}

Write-Host ""
Write-Host "iPhone-only wrist pose test" -ForegroundColor Green
Write-Host "1. Connect the iPhone by USB."
Write-Host "2. Unlock it and keep it trusted by this computer."
Write-Host "3. Open Record3D and start USB streaming."
Write-Host "4. Keep the hand completely still for the first 1-2 seconds after starting."
Write-Host "5. Then do ONE simple test motion:"
Write-Host "   - stillness test, OR pure rotation, OR left/right, OR forward/back, OR up/down."
Write-Host "6. Press q in the preview window to stop. Ctrl+C is also safe; press it once."
Write-Host ""
Read-Host "When Record3D is actively streaming, press ENTER"

& $python $recorder `
    --session-name $sessionName `
    --zero-seconds 1.5 `
    --zero-search-seconds 6 `
    --calibration $calibration `
    --html

if ($LASTEXITCODE -ne 0) {
    throw "The iPhone wrist pose test failed with exit code $LASTEXITCODE."
}

Write-Host ""
Write-Host "iPhone-only wrist test complete." -ForegroundColor Green
Write-Host "Session folder: iphone_wrist\recordings\$sessionName"
Write-Host "Trajectory CSV: iphone_wrist\recordings\$sessionName\trajectory.csv"
Write-Host "HTML replay: iphone_wrist\recordings\$sessionName\trajectory_3d_animation.html"
Read-Host "Press ENTER to close this window"
