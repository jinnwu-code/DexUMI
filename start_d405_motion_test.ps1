$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$python = "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe"
$recorder = Join-Path $repoRoot "wrist_camera\scripts\record_raw_session.py"
$motionPipeline = Join-Path $repoRoot "wrist_camera\scripts\run_d405_motion_pipeline.py"
$deviceSerial = "335122270271"
$sessionName = "d405_motion_capture_{0}" -f (Get-Date -Format "yyyyMMdd_HHmmss")

if (-not (Test-Path -LiteralPath $python)) {
    throw "The jinn-dexumi Python executable was not found: $python"
}
if (-not (Test-Path -LiteralPath $recorder)) {
    throw "The D405 recorder was not found: $recorder"
}
if (-not (Test-Path -LiteralPath $motionPipeline)) {
    throw "The D405 motion pipeline was not found: $motionPipeline"
}

Set-Location -LiteralPath $repoRoot

Write-Host "Checking the jinn-dexumi Python environment..." -ForegroundColor Cyan
& $python -c "import numpy, cv2, pyrealsense2; print('Environment check: OK')"
if ($LASTEXITCODE -ne 0) {
    throw "The jinn-dexumi Python dependency check failed."
}

Write-Host "Checking for the Intel RealSense D405..." -ForegroundColor Cyan
& $python $recorder --list
if ($LASTEXITCODE -ne 0) {
    throw "The RealSense device check failed. Close other camera programs and reconnect the D405."
}

Write-Host ""
Write-Host "The system is ready for a user-ended 6-DoF motion recording." -ForegroundColor Green
Write-Host "1. Hold still for about 3 seconds."
Write-Host "2. Move the hand through the complete path while rotating slowly."
Write-Host "3. There is no time limit. Stop only when your movement is complete."
Write-Host "4. Keep textured, well-lit surfaces about 15-40 cm from the camera."
Write-Host "5. To finish, press q in the selected preview, close it, or press Ctrl+C once."
Write-Host "   After stopping, leave this window open while the recorded trace HTML is generated."
Write-Host "6. A second window shows the calibrated hand path live during your movement."
Write-Host "   The final offline HTML is still generated afterward for higher accuracy."
Write-Host ""
Read-Host "Pick up and position the camera, then press ENTER to start"

$pipelineArgs = @(
    $motionPipeline,
    "--device", $deviceSerial,
    "--width", "640",
    "--height", "480",
    "--fps", "60",
    "--duration-s", "0",
    "--session-name", $sessionName
)

& $python @pipelineArgs
if ($LASTEXITCODE -ne 0) {
    throw "The D405 motion pipeline failed with exit code $LASTEXITCODE. The raw recording may still be saved."
}
Read-Host "Press ENTER to close this window"
