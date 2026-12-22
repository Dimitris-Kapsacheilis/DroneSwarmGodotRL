[CmdletBinding()]
param(
    [ValidateSet('legacy', 'shadow', 'enforce')][string]$AdjacentSafety,
    [switch]$CoordinatedFrontiers,
    [ValidateRange(0.0, 1.0)][double]$IndividualDiscoveryFraction = 0.0,
    [string]$ExperimentName = 'forest_coverage_block',
    [ValidateRange(1, 2147483647)][int]$Steps = 10000000,
    [ValidateRange(1, 64)][int]$Parallel = 32,
    [ValidateRange(0, 1000000)][double]$CollisionPenalty = 5000,
    [ValidateRange(0, 1000000)][double]$CompletionBonus = 5000,
    [ValidateRange(0, 1000000)][double]$CoverageRewardTotal = 2500,
    [ValidateRange(0, 1000)][double]$CoverageTimeCoefficient = 0.00005,
    [ValidateRange(0, 1000000)][double]$CoverageSpeedBonus = 2000,
    [ValidateRange(1, 120)][int]$Speedup = 4,
    [ValidateRange(0, 6)][int]$NfzCount = 0,
    [ValidateRange(1, 2147483647)][int]$EpisodeTicks = 10000,
    [ValidateRange(1, 2147483647)][int]$BatteryTicks = 1000000,
    [ValidateRange(0, 2147483646)][int]$Seed = 1,
    [ValidateRange(1024, 65535)][int]$Port = 11008,
    [ValidateSet('cuda', 'cpu', 'auto')][string]$Device = 'cuda',
    [switch]$Render,
    [ValidateRange(0, 64)][int]$RenderCount = 0,
    [string]$GodotPath = (Join-Path $env:USERPROFILE 'Documents\godot.exe')
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$python = Join-Path $project '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python -PathType Leaf)) { throw "Python not found: $python" }
if (-not (Test-Path -LiteralPath $GodotPath -PathType Leaf)) { throw "Godot not found: $GodotPath" }
if ($Port + $Parallel - 1 -gt 65535) { throw 'The requested port range exceeds 65535.' }
if ($Render -and -not $PSBoundParameters.ContainsKey('RenderCount')) { $RenderCount = $Parallel }
if ($RenderCount -gt $Parallel) { throw 'RenderCount cannot exceed Parallel.' }
$GodotPath = (Resolve-Path -LiteralPath $GodotPath).Path
Push-Location -LiteralPath $project
try {
    $batterySeconds = ($BatteryTicks / 60.0).ToString('R', [System.Globalization.CultureInfo]::InvariantCulture)
    $safetyArgs = @()
    if ($AdjacentSafety) { $safetyArgs = @('--adjacent_safety', $AdjacentSafety) }
    $coordinationArgs = @()
    if ($CoordinatedFrontiers) { $coordinationArgs += '--coordinated_frontiers' }
    if ($PSBoundParameters.ContainsKey('IndividualDiscoveryFraction')) {
        $coordinationArgs += @('--individual_discovery_fraction', $IndividualDiscoveryFraction.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture))
    }
    & $python -u training/train_sb3.py @safetyArgs @coordinationArgs --godot_path $GodotPath --scenario forest --mission coverage `
        --action_mode adjacent26 --nfz_training block --nfz_count $NfzCount --ppo_preset small `
        --collision_penalty $CollisionPenalty.ToString([System.Globalization.CultureInfo]::InvariantCulture) `
        --completion_bonus $CompletionBonus.ToString([System.Globalization.CultureInfo]::InvariantCulture) `
        --coverage_reward_total $CoverageRewardTotal.ToString([System.Globalization.CultureInfo]::InvariantCulture) `
        --coverage_time_coefficient $CoverageTimeCoefficient.ToString([System.Globalization.CultureInfo]::InvariantCulture) `
        --coverage_speed_bonus $CoverageSpeedBonus.ToString([System.Globalization.CultureInfo]::InvariantCulture) `
        --macro_actions --n_parallel $Parallel --speedup $Speedup --device $Device --max_episode_timesteps $EpisodeTicks --battery_seconds $batterySeconds `
        --seed $Seed --port $Port --timesteps $Steps --experiment_name $ExperimentName --render_count $RenderCount
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}
exit $code
