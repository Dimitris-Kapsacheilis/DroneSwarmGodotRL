[CmdletBinding()]
param(
    [switch]$MovingObstacles,
    [ValidateSet('legacy', 'shadow', 'enforce')][string]$AdjacentSafety,
    [ValidateRange(1, 2147483647)][int]$Steps = 50000,
    [ValidateRange(0, 2147483646)][int]$Seed = 1,
    [ValidateRange(1024, 65535)][int]$Port = 11008,
    [ValidateRange(1, 120)][int]$Speedup = 4,
    [ValidateRange(1, 64)][int]$Parallel = 1,
    [ValidateRange(0, 2147483647)][int]$LogEvery = 5,
    [ValidateRange(1, 2147483647)][int]$EpisodeTicks = 5400,
    [ValidateRange(0.5, 600.0)][double]$HeatDecaySeconds = 300.0,
    [ValidateRange(0.000001, 0.999999)][double]$Gamma = 0.997,
    [ValidateRange(0, 1000000)][double]$HeatRewardWeight = 150.0,
    [ValidateRange(0, 1000000)][double]$TeamGainRewardWeight = 200.0,
    [ValidateRange(0, 1000000)][double]$DroneGainRewardWeight = 450.0,
    [ValidateRange(1.0, 600.0)][double]$RevisitSeconds = 12.0,
    [ValidateRange(0, 1000000)][double]$RevisitRewardWeight = 300.0,
    [ValidateSet('cuda', 'cpu', 'auto')][string]$Device = 'cuda',
    [string]$Experiment,
    [ValidateSet('standard', 'open', 'cluttered', 'forest')][string]$Scenario = 'standard',
    [string]$ResumeFrom,
    [ValidateRange(0.00000001, 1.0)][double]$ResumeLearningRate = 0.00005,
    [string]$GodotPath = (Join-Path $env:USERPROFILE 'Documents\godot.exe'),
    [switch]$Render,
    [switch]$AirSim,
    [string]$AirSimUrl,
    [switch]$PenalizeNfz,
    [switch]$BlockNfz,
    [switch]$Smoke
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$python = Join-Path $project '.venv\Scripts\python.exe'
$trainer = Join-Path $PSScriptRoot 'train_sb3.py'
if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "Project Python was not found at $python. Set up the training venv first."
}
if (-not (Test-Path -LiteralPath $GodotPath -PathType Leaf)) {
    throw "Godot was not found at $GodotPath. Pass -GodotPath with the full executable path."
}
$GodotPath = (Resolve-Path -LiteralPath $GodotPath).Path

if ($Render -and -not $PSBoundParameters.ContainsKey('Speedup')) { $Speedup = 1 }
$rolloutSteps = 512
if ($Smoke) {
    $EpisodeTicks = 8
    $Steps = 3 * $EpisodeTicks
    $rolloutSteps = 8
    $LogEvery = 1
}
if (-not $Experiment) { $Experiment = if ($Smoke) { 'patrol_macro_smoke' } else { 'patrol_macro' } }
if ($BlockNfz -and $PenalizeNfz) { throw 'Choose either -BlockNfz or -PenalizeNfz, not both.' }
$nfz = if ($BlockNfz -or ($PSBoundParameters.ContainsKey('PenalizeNfz') -and -not $PenalizeNfz)) { 'block' } else { 'penalize' }
$invariant = [System.Globalization.CultureInfo]::InvariantCulture

$trainArgs = @(
    '--godot_path', $GodotPath, '--device', $Device, '--speedup', $Speedup, '--port', $Port, '--seed', $Seed, '--n_parallel', $Parallel,
    '--scenario', $Scenario, '--mission', 'patrol', '--action_mode', 'trajectory',
    '--macro_actions', '--mpc_prediction_horizon', '20', '--mpc_execution_steps', '3',
    '--action_repeat', '1', '--max_episode_timesteps', $EpisodeTicks, '--n_steps', $rolloutSteps,
    '--heat_decay_seconds', $HeatDecaySeconds.ToString($invariant), '--gamma', $Gamma.ToString($invariant),
    '--patrol_heat_reward_weight', $HeatRewardWeight.ToString($invariant),
    '--patrol_team_gain_reward_weight', $TeamGainRewardWeight.ToString($invariant),
    '--patrol_drone_gain_reward_weight', $DroneGainRewardWeight.ToString($invariant),
    '--patrol_revisit_seconds', $RevisitSeconds.ToString($invariant),
    '--patrol_revisit_reward_weight', $RevisitRewardWeight.ToString($invariant),
    '--timesteps', $Steps, '--experiment_name', $Experiment, '--nfz_training', $nfz,
    '--episode_log_every', $LogEvery
)
if ($AdjacentSafety) { $trainArgs += @('--adjacent_safety', $AdjacentSafety) }
if ($Render) { $trainArgs += '--viz' }
if ($AirSim) { $trainArgs += '--airsim_bridge' }
if ($AirSimUrl) { $trainArgs += @('--airsim_url', $AirSimUrl) }
if ($ResumeFrom) {
    if (-not [System.IO.Path]::IsPathRooted($ResumeFrom)) { $ResumeFrom = Join-Path $project $ResumeFrom }
    $trainArgs += @('--resume_model_path', (Resolve-Path -LiteralPath $ResumeFrom).Path,
        '--resume_learning_rate', $ResumeLearningRate.ToString($invariant))
}

Push-Location -LiteralPath $project
try {
    if ($MovingObstacles) { $trainArgs += "--moving_obstacles" }
    & $python -u $trainer @trainArgs
    $trainerExitCode = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $trainerExitCode
