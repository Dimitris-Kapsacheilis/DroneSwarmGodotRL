[CmdletBinding()]
param(
    [switch]$MovingObstacles,
    [ValidateSet('off','mixed','crossing')][string]$MovingEncounters = 'off',
    [ValidateSet('legacy', 'shadow', 'enforce', 'estimated')][string]$AdjacentSafety,
    [switch]$CoordinatedFrontiers,
    [switch]$DomainRandomization,
    [ValidateRange(0.0, 30.0)][Nullable[double]]$WindMps,
    [ValidateRange(0.0, 1000.0)][double]$DroneAirspeedMps = 10.0,
    [switch]$OnboardArbitration,
    [switch]$ObservationAges,
    [ValidateSet('compact','standard','wide')][string]$ForestExtent = 'standard',
    [ValidateSet('auto','forest','corridor','irregular')][string]$DomainMapFamily = 'auto',
    [string]$DomainProfileFile,
    [ValidateRange(0.0, 0.99)][double]$BatteryReserveAbortThreshold = 0.0,
    [ValidateSet('abort', 'return', 'land')][string]$BatteryReserveMode = 'abort',
    [ValidateRange(0.0, 1.0)][double]$DomainCleanFraction = 0.2,
    [ValidateRange(0.0, 1.5)][double]$DomainSeverity = 1.0,
    [string[]]$DomainSources = @('localization', 'sensing', 'communications', 'motion', 'wind', 'map', 'battery'),
    [ValidateRange(0.0, 1.0)][double]$IndividualDiscoveryFraction = 0.0,
    [string]$ExperimentName = 'forest_coverage_block',
    [ValidateRange(1, 2147483647)][int]$Steps = 10000000,
    [ValidateRange(0, 2147483647)][int]$CheckpointFrequency = 10000,
    [switch]$SaveInitialModel,
    [ValidateRange(2, 2147483647)][int]$RolloutSteps = 256,
    [ValidateRange(0.000000001, 1.0)][double]$LearningRate = 0.0003,
    [ValidateRange(0.0, 1.0)][double]$EntropyCoefficient = 0.0001,
    [ValidateRange(1, 64)][int]$Parallel = 32,
    [ValidateRange(0, 1000000)][double]$CollisionPenalty = 5000,
    [ValidateRange(0, 1000000)][double]$ObstacleRiskWeight = 0,
    [ValidateRange(0, 1000000)][double]$CompletionBonus = 5000,
    [ValidateRange(0, 1000000)][double]$CoverageRewardTotal = 2500,
    [ValidateRange(0, 1000)][double]$CoverageTimeCoefficient = 0.00005,
    [ValidateRange(0, 1000000)][double]$CoverageSpeedBonus = 2000,
    [ValidateRange(1, 120)][int]$Speedup = 4,
    [ValidateRange(0, 6)][int]$NfzCount = 0,
    [ValidateRange(1, 2147483647)][int]$EpisodeTicks = 15000,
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
if ($DomainProfileFile) { $DomainProfileFile = (Resolve-Path -LiteralPath $DomainProfileFile).Path }
Push-Location -LiteralPath $project
try {
    $batterySeconds = ($BatteryTicks / 60.0).ToString('R', [System.Globalization.CultureInfo]::InvariantCulture)
    $safetyArgs = @()
    if ($AdjacentSafety) { $safetyArgs = @('--adjacent_safety', $AdjacentSafety) }
    $coordinationArgs = @('--battery_reserve_abort_threshold', $BatteryReserveAbortThreshold.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture), '--battery_reserve_mode', $BatteryReserveMode)
    $coordinationArgs += @('--forest_extent', $ForestExtent, '--domain_map_family', $DomainMapFamily)
    $coordinationArgs += @('--drone_airspeed_mps', $DroneAirspeedMps.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture))
    $coordinationArgs += @('--n_steps', $RolloutSteps, '--learning_rate', $LearningRate.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture), '--entropy_coefficient', $EntropyCoefficient.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture))
    $coordinationArgs += @('--obstacle_risk_weight', $ObstacleRiskWeight.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture))
    $coordinationArgs += @('--save_checkpoint_frequency', $CheckpointFrequency)
    if ($SaveInitialModel) { $coordinationArgs += '--save_initial_model' }
    if ($DomainRandomization -and $DomainSources -contains 'wind') {
        $effectiveWind = if ($null -ne $WindMps) { [double]$WindMps } else { 5.0 }
        $coordinationArgs += @('--wind_mps', $effectiveWind.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture))
    } elseif ($null -ne $WindMps) {
        throw 'WindMps requires domain randomization with wind enabled.'
    }
    $coordinationArgs += @('--moving_encounters', $MovingEncounters)
    if ($MovingObstacles) { $coordinationArgs += "--moving_obstacles" }
    if ($OnboardArbitration) { $coordinationArgs += '--onboard_arbitration' }
    if ($ObservationAges) { $coordinationArgs += '--observation_ages' }
    if ($DomainProfileFile) { $coordinationArgs += @('--domain_profile_file', $DomainProfileFile) }
    if ($DomainRandomization) {
        $coordinationArgs += @('--domain_randomization', '--domain_severity', $DomainSeverity.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture), '--domain_clean_fraction', $DomainCleanFraction.ToString('R', [System.Globalization.CultureInfo]::InvariantCulture), '--domain_sources', ($DomainSources -join ','))
    }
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
