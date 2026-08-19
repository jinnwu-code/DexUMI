$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$python = "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe"
$recorder = Join-Path $repoRoot "iphone_wrist\scripts\record_iphone_wrist_pose.py"
$calibration = Join-Path $repoRoot "iphone_wrist\calibration\iphone_to_hand_axes.json"
$sessionName = "iphone_wrist_xyz_{0}" -f (Get-Date -Format "yyyyMMdd_HHmmss")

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
& $python -c "from record3d import Record3DStream; import numpy, pandas, plotly; print('iPhone wrist XYZ environment check: OK')"
if ($LASTEXITCODE -ne 0) {
    throw "Dependency check failed."
}

Write-Host ""
Write-Host "iPhone-only XYZ test - rotation locked in output" -ForegroundColor Green
Write-Host "1. Connect the iPhone by USB."
Write-Host "2. Unlock it and keep it trusted by this computer."
Write-Host "3. Open Record3D and start USB streaming."
Write-Host "4. Keep the phone/hand still for the first 1-2 seconds."
Write-Host "5. Do ONE position-only motion:"
Write-Host "   - left/right only, OR forward/back only, OR up/down only."
Write-Host "6. Try not to rotate the phone during this test."
Write-Host "7. Press q in the preview window to stop. Ctrl+C is also safe; press it once."
Write-Host ""
Read-Host "When Record3D is actively streaming, press ENTER"

& $python $recorder `
    --session-name $sessionName `
    --zero-seconds 1.5 `
    --zero-search-seconds 6 `
    --calibration $calibration `
    --position-only `
    --html

if ($LASTEXITCODE -ne 0) {
    throw "The iPhone wrist XYZ test failed with exit code $LASTEXITCODE."
}

Write-Host ""
Write-Host "iPhone-only XYZ test complete." -ForegroundColor Green
Write-Host "Session folder: iphone_wrist\recordings\$sessionName"
Write-Host "Trajectory CSV: iphone_wrist\recordings\$sessionName\trajectory.csv"
Write-Host "HTML replay: iphone_wrist\recordings\$sessionName\trajectory_3d_animation.html"
Read-Host "Press ENTER to close this window"
