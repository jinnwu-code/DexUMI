$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$python = "C:\Users\weiyu\miniconda3\envs\jinn-dexumi\python.exe"
$d405Pipeline = Join-Path $repoRoot "wrist_camera\scripts\run_d405_motion_pipeline.py"
$iphoneRecorder = Join-Path $repoRoot "wrist_camera\scripts\record_iphone_pose_session.py"
$trajectoryAnimation = Join-Path $repoRoot "wrist_camera\scripts\visualize_offline_pose_3d_animation.py"
$fusionScript = Join-Path $repoRoot "wrist_camera\scripts\fuse_d405_xyz_iphone_angles.py"
$deviceSerial = "335122270271"
$sessionName = "d405_iphone_motion_capture_{0}" -f (Get-Date -Format "yyyyMMdd_HHmmss")
$iphoneTempSessionName = "$sessionName`_iphone_tmp"
$stopFile = Join-Path $env:TEMP "$sessionName.stop"
$liveIphoneOrientation = Join-Path $env:TEMP "$sessionName.iphone_live_orientation.json"
$iphoneLog = Join-Path $env:TEMP "$sessionName.iphone_pose.log"
$iphoneErrLog = Join-Path $env:TEMP "$sessionName.iphone_pose.err.log"

if (Test-Path -LiteralPath $stopFile) {
    Remove-Item -LiteralPath $stopFile -Force
}
if (Test-Path -LiteralPath $liveIphoneOrientation) {
    Remove-Item -LiteralPath $liveIphoneOrientation -Force
}
if (-not (Test-Path -LiteralPath $python)) {
    throw "The jinn-dexumi Python executable was not found: $python"
}
if (-not (Test-Path -LiteralPath $d405Pipeline)) {
    throw "The D405 motion pipeline was not found: $d405Pipeline"
}
if (-not (Test-Path -LiteralPath $iphoneRecorder)) {
    throw "The iPhone pose recorder was not found: $iphoneRecorder"
}
if (-not (Test-Path -LiteralPath $trajectoryAnimation)) {
    throw "The trajectory animation script was not found: $trajectoryAnimation"
}
if (-not (Test-Path -LiteralPath $fusionScript)) {
    throw "The D405+iPhone fusion script was not found: $fusionScript"
}

Set-Location -LiteralPath $repoRoot

Write-Host "Checking Python dependencies..." -ForegroundColor Cyan
& $python -c "import pyrealsense2; from record3d import Record3DStream; import scipy; print('D405 + Record3D environment check: OK')"
if ($LASTEXITCODE -ne 0) {
    throw "Dependency check failed."
}

Write-Host ""
Write-Host "Combined D405 + iPhone motion recording" -ForegroundColor Green
Write-Host "1. Keep the iPhone unlocked, trusted, and Record3D actively streaming over USB."
Write-Host "2. Keep the D405 connected."
Write-Host "3. The D405 records 640x480 at 60 Hz."
Write-Host "4. The iPhone records the authoritative wrist xyz + angles at about 60 Hz."
Write-Host "5. Stop the D405 preview with q, close the preview, or press Ctrl+C once."
Write-Host "   After stopping, leave this window open while files and HTML are generated."
Write-Host ""
Read-Host "When both D405 and Record3D are ready, press ENTER"

$iphoneArgs = @(
    "`"$iphoneRecorder`"",
    "--session-name", $iphoneTempSessionName,
    "--duration-s", "0",
    "--stop-file", "`"$stopFile`"",
    "--live-pose-json", "`"$liveIphoneOrientation`""
)
$iphoneArgLine = $iphoneArgs -join " "

Write-Host "Starting iPhone pose recorder..." -ForegroundColor Cyan
$iphoneProcess = Start-Process -FilePath $python -ArgumentList $iphoneArgLine -WorkingDirectory $repoRoot -NoNewWindow -PassThru -RedirectStandardOutput $iphoneLog -RedirectStandardError $iphoneErrLog
Start-Sleep -Seconds 2
if ($iphoneProcess.HasExited) {
    if (Test-Path -LiteralPath $iphoneLog) {
        Get-Content -LiteralPath $iphoneLog
    }
    throw "The iPhone pose recorder exited before the D405 recording started."
}

$d405ExitCode = 0
$d405Error = $null
$d405Args = @(
    $d405Pipeline,
    "--device", $deviceSerial,
    "--width", "640",
    "--height", "480",
    "--fps", "60",
    "--duration-s", "0",
    "--session-name", $sessionName,
    "--live-iphone-orientation-json", $liveIphoneOrientation
)

try {
    Write-Host "Starting D405 recording: $sessionName" -ForegroundColor Cyan
    & $python @d405Args
    $d405ExitCode = $LASTEXITCODE
    if ($d405ExitCode -ne 0) {
        $d405Error = "The D405 motion pipeline failed with exit code $d405ExitCode."
    }
}
finally {
    New-Item -Path $stopFile -ItemType File -Force | Out-Null
    if ($iphoneProcess -and -not $iphoneProcess.HasExited) {
        Wait-Process -Id $iphoneProcess.Id -Timeout 15 -ErrorAction SilentlyContinue
    }
    if ($iphoneProcess -and -not $iphoneProcess.HasExited) {
        Stop-Process -Id $iphoneProcess.Id -Force
    }
    if (Test-Path -LiteralPath $iphoneLog) {
        Write-Host ""
        Write-Host "iPhone pose recorder log:" -ForegroundColor Cyan
        Get-Content -LiteralPath $iphoneLog
    }
    if (Test-Path -LiteralPath $iphoneErrLog) {
        $errContent = Get-Content -LiteralPath $iphoneErrLog
        if ($errContent) {
            Write-Host ""
            Write-Host "iPhone pose recorder error log:" -ForegroundColor Yellow
            $errContent
        }
    }
    if (Test-Path -LiteralPath $stopFile) {
        Remove-Item -LiteralPath $stopFile -Force
    }
    if (Test-Path -LiteralPath $liveIphoneOrientation) {
        Remove-Item -LiteralPath $liveIphoneOrientation -Force
    }
}

$targetSessionDir = Join-Path $repoRoot "wrist_camera\recordings\$sessionName"
$iphoneTempDir = Join-Path $repoRoot "wrist_camera\recordings\$iphoneTempSessionName\sidecars\iphone_pose"
$iphoneTargetDir = Join-Path $targetSessionDir "sidecars\iphone_pose"
if (Test-Path -LiteralPath $iphoneTempDir) {
    New-Item -Path (Split-Path -Parent $iphoneTargetDir) -ItemType Directory -Force | Out-Null
    if (Test-Path -LiteralPath $iphoneTargetDir) {
        Remove-Item -LiteralPath $iphoneTargetDir -Recurse -Force
    }
    Move-Item -LiteralPath $iphoneTempDir -Destination $iphoneTargetDir
    $iphoneTempSessionDir = Join-Path $repoRoot "wrist_camera\recordings\$iphoneTempSessionName"
    if (Test-Path -LiteralPath $iphoneTempSessionDir) {
        Remove-Item -LiteralPath $iphoneTempSessionDir -Recurse -Force
    }
}

$iphoneTrajectory = Join-Path $repoRoot "wrist_camera\recordings\$sessionName\sidecars\iphone_pose\trajectory.csv"
$iphoneHtml = Join-Path $repoRoot "wrist_camera\recordings\$sessionName\sidecars\iphone_pose\trajectory_3d_animation.html"
if (Test-Path -LiteralPath $iphoneTrajectory) {
    Write-Host "Creating iPhone wrist-pose HTML replay..." -ForegroundColor Cyan
    & $python $trajectoryAnimation `
        --trajectory $iphoneTrajectory `
        --output $iphoneHtml `
        --stride 1 `
        --axis-scale 0.03 `
        --frame-ms 17 `
        --playback-hz 60 `
        --axis-label-prefix iphone `
        --title "Record3D iPhone Wrist Pose 60 Hz Replay"
}

$poseOutputRoot = Join-Path $repoRoot "wrist_camera\captures\offline_pose_outputs"
$d405HandTrajectory = Join-Path $poseOutputRoot "$sessionName`_open3d_partial\hand_calibrated\trajectory.csv"
if (-not (Test-Path -LiteralPath $d405HandTrajectory)) {
    $d405HandTrajectory = Join-Path $poseOutputRoot "$sessionName`_open3d_loop\hand_calibrated\trajectory.csv"
}
$fusedDir = Join-Path $poseOutputRoot "$sessionName`_d405_xyz_iphone_angles"
$fusedTrajectory = Join-Path $fusedDir "trajectory.csv"
$fusedHtml = Join-Path $fusedDir "trajectory_3d_animation.html"
if ((Test-Path -LiteralPath $d405HandTrajectory) -and (Test-Path -LiteralPath $iphoneTrajectory)) {
    Write-Host "Creating fused replay: D405 XYZ + iPhone angles..." -ForegroundColor Cyan
    & $python $fusionScript `
        --d405-trajectory $d405HandTrajectory `
        --recording-session $targetSessionDir `
        --iphone-trajectory $iphoneTrajectory `
        --output-dir $fusedDir
    if ($LASTEXITCODE -gt 1) {
        Write-Host "Fused trajectory generation failed with exit code $LASTEXITCODE." -ForegroundColor Yellow
    }
    if (Test-Path -LiteralPath $fusedTrajectory) {
        & $python $trajectoryAnimation `
            --trajectory $fusedTrajectory `
            --output $fusedHtml `
            --stride 1 `
            --axis-scale 0.03 `
            --frame-ms 17 `
            --playback-hz 60 `
            --axis-label-prefix wrist `
            --title "Fused Wrist Replay - D405 XYZ + iPhone Angles"
    }
}
else {
    Write-Host "Fused replay skipped because D405 hand trajectory or iPhone trajectory was not found." -ForegroundColor Yellow
}

Write-Host ""
Write-Host "Combined recording complete." -ForegroundColor Green
Write-Host "Session: wrist_camera\recordings\$sessionName"
Write-Host "iPhone pose: wrist_camera\recordings\$sessionName\sidecars\iphone_pose\trajectory.csv"
Write-Host "iPhone pose HTML: wrist_camera\recordings\$sessionName\sidecars\iphone_pose\trajectory_3d_animation.html"
Write-Host "Fused D405 XYZ + iPhone angles: wrist_camera\captures\offline_pose_outputs\$sessionName`_d405_xyz_iphone_angles\trajectory.csv"
Write-Host "Fused replay HTML: wrist_camera\captures\offline_pose_outputs\$sessionName`_d405_xyz_iphone_angles\trajectory_3d_animation.html"
if ($d405Error) {
    throw $d405Error
}
Read-Host "Press ENTER to close this window"
