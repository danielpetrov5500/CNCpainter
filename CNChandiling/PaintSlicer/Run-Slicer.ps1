$ErrorActionPreference = 'Stop'
$slicerArgs = @($args)
if (!$slicerArgs.Count) { $slicerArgs = @('--demo') }

if ($slicerArgs -notcontains '--domain' -and $slicerArgs -notcontains '--offline') {
    $launchers = @(Get-Process -Name RobotPainterCNC -ErrorAction SilentlyContinue)
    if ($launchers.Count -ne 1) {
        throw 'Open one RobotPainterCNC.exe session with the ESP32 bridge OFF, or pass --domain from its session log.'
    }
    # Keep in sync with the launcher’s ROS-domain assignment.
    $slicerArgs += @('--domain', (20 + $launchers[0].Id % 81))
}

$prefix = Join-Path $env:USERPROFILE 'cnc-painter\.pixi\envs\default'
$python = Join-Path $prefix 'python.exe'
if (!(Test-Path -LiteralPath $python)) {
    throw 'Open RobotPainterCNC.exe once to set up the MoveIt environment.'
}
$env:PATH = "$prefix;$prefix\Library\bin;$prefix\Scripts;$env:PATH"
$env:AMENT_PREFIX_PATH = "$prefix\Library"
& $python -B (Join-Path $PSScriptRoot 'slicer.py') @slicerArgs
exit $LASTEXITCODE
