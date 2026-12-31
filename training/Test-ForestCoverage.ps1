[CmdletBinding()]
param(
    [switch]$MovingObstacles,
    [ValidateSet('legacy', 'shadow', 'enforce', 'estimated')][string]$AdjacentSafety,
    [string]$Run,
    [string]$Checkpoint = 'best_model.zip',
    [int[]]$Seeds = @(101),
    [ValidateRange(1, 1000)][int]$Episodes = 1,
    [ValidateRange(1, 120)][int]$Speedup = 4,
    [ValidateRange(1024, 65535)][int]$Port = 49290,
    [switch]$Headless,
    [string]$GodotPath = (Join-Path $env:USERPROFILE 'Documents\godot.exe')
)
$ErrorActionPreference = 'Stop'
if (-not $Run) {
    $latest = Get-ChildItem (Join-Path $PSScriptRoot 'runs') -Directory -Filter 'forest_coverage_block_*' |
        Where-Object { Test-Path (Join-Path $_.FullName $Checkpoint) -PathType Leaf } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $latest) { throw "No forest run contains $Checkpoint. Pass -Run and -Checkpoint." }
    $Run = $latest.FullName
}
$render = -not $Headless
$safetyArgs = @{}
if ($MovingObstacles) { $safetyArgs["MovingObstacles"] = $true }
if ($AdjacentSafety) { $safetyArgs.AdjacentSafety = $AdjacentSafety }
& (Join-Path $PSScriptRoot 'Test-Patrol.ps1') -Run $Run -Checkpoints $Checkpoint -Seeds $Seeds `
    -Episodes $Episodes -Port $Port -GodotPath $GodotPath -Speedup $Speedup -Render:$render -Plots @safetyArgs
exit $LASTEXITCODE
