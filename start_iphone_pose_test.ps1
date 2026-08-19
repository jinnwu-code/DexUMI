$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$python = "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe"
$recorder = Join-Path $repoRoot "wrist_camera\scripts\record_iphone_pose_session.py"
$sessionName = "iphone_pose_{0}" -f (Get-Date -Format "yyyyMMdd_HHmmss")

if (-not (Test-Path -LiteralPath $python)) {
    throw "The jinn-dexumi Python executable was not found: $python"
}
if (-not (Test-Path -LiteralPath $recorder)) {
    throw "The iPhone pose recorder was not found: $recorder"
}

Set-Location -LiteralPath $repoRoot

Write-Host "Checking the jinn-dexumi Python environment..." -ForegroundColor Cyan
& $python -c "from record3d import Record3DStream; import scipy; print('Record3D environment check: OK')"
if ($LASTEXITCODE -ne 0) {
    throw "Record3D Python dependency check failed."
}

Write-Host ""
Write-Host "iPhone Record3D pose test" -ForegroundColor Green
Write-Host "1. Connect the iPhone by USB."
Write-Host "2. Unlock it and tap Trust This Computer if asked."
Write-Host "3. Open the Record3D app."
Write-Host "4. Start/enable USB streaming in Record3D."
Write-Host "5. Keep the phone awake while this test runs."
Write-Host ""
Read-Host "When the iPhone app is ready, press ENTER"

& $python $recorder --session-name $sessionName --duration-s 10
if ($LASTEXITCODE -ne 0) {
    throw "The iPhone pose test failed with exit code $LASTEXITCODE."
}

Read-Host "Press ENTER to close this window"
