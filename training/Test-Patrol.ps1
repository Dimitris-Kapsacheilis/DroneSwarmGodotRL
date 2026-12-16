[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Run,
    [string[]]$Checkpoints,
    [ValidateSet('open', 'standard', 'cluttered', 'forest')][string[]]$Scenarios,
    [int[]]$Seeds = @(101, 202, 303, 404, 505),
    [ValidateRange(1, 1000)][int]$Episodes = 1,
    [ValidateRange(1, 120)][int]$Speedup,
    [ValidateRange(1, 2147483647)][int]$EpisodeTicks,
    [ValidateRange(1.0, 600.0)][double]$RevisitSeconds,
    [ValidateRange(1024, 65535)][int]$Port = 11008,
    [ValidateSet('block', 'penalize')][string]$NfzMode,
    [string]$GodotPath = (Join-Path $env:USERPROFILE 'Documents\godot.exe'),
    [switch]$Render,
    [switch]$AirSim,
    [string]$AirSimUrl,
    [switch]$CompareRandom,
    [switch]$CompareIdle,
    [switch]$CompareSweep,
    [switch]$Stochastic
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$python = Join-Path $project '.venv\Scripts\python.exe'
$evaluator = Join-Path $PSScriptRoot 'evaluate.py'
$runs = Join-Path $PSScriptRoot 'runs'
if (-not [System.IO.Path]::IsPathRooted($Run)) { $Run = Join-Path $runs $Run }
$Run = (Resolve-Path -LiteralPath $Run).Path
$GodotPath = (Resolve-Path -LiteralPath $GodotPath).Path
if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "Project Python was not found at $python. Set up the training venv first."
}
if ($Render -and -not $PSBoundParameters.ContainsKey('Seeds')) { $Seeds = @(101) }
if (-not $Checkpoints) {
    $Checkpoints = @(@('final_model.zip', 'interrupted_model.zip', 'best_model.zip') |
        Where-Object { Test-Path -LiteralPath (Join-Path $Run $_) -PathType Leaf } |
        Select-Object -First 1)
    if (-not $Checkpoints) { throw "No default checkpoint found in $Run. Pass -Checkpoints with a saved snapshot." }
}
$models = foreach ($checkpoint in $Checkpoints) {
    if (-not [System.IO.Path]::IsPathRooted($checkpoint)) { $checkpoint = Join-Path $Run $checkpoint }
    (Resolve-Path -LiteralPath $checkpoint).Path
}
$evalArgs = @('--match_run', $Run, '--godot_path', $GodotPath, '--port', $Port, '--episodes', $Episodes)
$evalArgs += @('--seeds') + $Seeds + @('--model') + $models
if ($Scenarios) { $evalArgs += @('--scenarios') + $Scenarios }
if ($Render) { $evalArgs += '--viz' }
if ($AirSim) { $evalArgs += '--airsim_bridge' }
if ($AirSimUrl) { $evalArgs += @('--airsim_url', $AirSimUrl) }
if ($PSBoundParameters.ContainsKey('Speedup')) { $evalArgs += @('--speedup', $Speedup) }
elseif ($Render) { $evalArgs += @('--speedup', 1) }
if ($NfzMode) { $evalArgs += @('--nfz_training', $NfzMode) }
if ($PSBoundParameters.ContainsKey('EpisodeTicks')) { $evalArgs += @('--max_episode_timesteps', $EpisodeTicks) }
if ($PSBoundParameters.ContainsKey('RevisitSeconds')) { $evalArgs += @('--patrol_revisit_seconds', $RevisitSeconds.ToString([System.Globalization.CultureInfo]::InvariantCulture)) }
if ($CompareRandom) { $evalArgs += '--compare_random' }
if ($CompareIdle) { $evalArgs += '--compare_idle' }
if ($CompareSweep) { $evalArgs += '--compare_sweep' }
if ($Stochastic) { $evalArgs += '--stochastic' }

Push-Location -LiteralPath $project
try {
    & $python -u $evaluator @evalArgs
    $evaluationExitCode = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $evaluationExitCode
