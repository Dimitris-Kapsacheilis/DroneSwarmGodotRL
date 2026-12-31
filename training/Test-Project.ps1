[CmdletBinding()]
param(
    [string]$GodotPath = (Join-Path $env:USERPROFILE 'Documents\godot.exe'),
    [ValidateRange(1024, 65535)][int]$Port = 49161,
    [switch]$Render
)

$ErrorActionPreference = 'Stop'
$GodotPath = (Resolve-Path -LiteralPath $GodotPath).Path
$project = Split-Path -Parent $PSScriptRoot
$python = Join-Path $project '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "Project Python was not found at $python. Set up the training venv first."
}

$logDir = Join-Path $project '.godot\project_checks'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null

function Write-CheckFailureLog([string]$Log) {
    if (Test-Path -LiteralPath $Log -PathType Leaf) {
        Get-Content -LiteralPath $Log -Tail 80 | Write-Host
    }
}

function Invoke-PythonCheck([string]$Name, [string[]]$PythonArgs) {
    $log = Join-Path $logDir "$Name.log"
    & $python @PythonArgs *> $log
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) {
        Write-CheckFailureLog $log
        throw "Python check failed: $Name (exit $exitCode, see $log)"
    }
    Write-Host "Passed $Name (see $log)"
}

function Invoke-GodotCheck([string]$Name, [switch]$Headless, [string[]]$UserArgs = @()) {
    $log = Join-Path $logDir "$Name.log"
    if (Test-Path -LiteralPath $log -PathType Leaf) {
        Remove-Item -LiteralPath $log
    }
    $godotArgs = @('--path', '.', '--script', "res://training/tests/$Name.gd", '--quit-after', 900,
        '--max-fps', 120, '--log-file', ('"{0}"' -f $log))
    if ($Headless) { $godotArgs += '--headless' }
    else { $godotArgs += @('--resolution', '1280x800') }
    $godotArgs += @('--', "--port=$Port") + $UserArgs
    $process = Start-Process -FilePath $GodotPath -WorkingDirectory $project -ArgumentList $godotArgs -WindowStyle Hidden -Wait -PassThru
    if (-not (Test-Path -LiteralPath $log -PathType Leaf)) {
        throw "Godot check produced no log: $Name (exit $($process.ExitCode))"
    }
    $lines = @(Get-Content -LiteralPath $log)
    if ($process.ExitCode -ne 0 -or $lines -match 'SCRIPT ERROR:' -or -not ($lines -match '^Passed ')) {
        Write-CheckFailureLog $log
        throw "Godot check failed: $Name (exit $($process.ExitCode), see $log)"
    }
    $lines -match '^Passed ' | Write-Host
}

Push-Location -LiteralPath $project
$previousPythonPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = $PSScriptRoot
    Invoke-PythonCheck python_unit -PythonArgs @('-m', 'unittest', 'discover', '-s', 'training/tests', '-p', 'test_*.py')

    Invoke-GodotCheck grid_state -Headless
    Invoke-GodotCheck grid_navigation -Headless
    Invoke-GodotCheck forest_map -Headless
    Invoke-GodotCheck moving_encounters -Headless
    Invoke-GodotCheck moving_shapes -Headless
    Invoke-GodotCheck moving_box_crossing -Headless
    Invoke-GodotCheck wildlife -Headless
    Invoke-GodotCheck wildlife_voxels -Headless
    Invoke-GodotCheck wildlife_avoidance -Headless
    Invoke-GodotCheck wildlife_crossing -Headless
    Invoke-GodotCheck wildlife_swept -Headless
    Invoke-GodotCheck wildlife_reward -Headless
    Invoke-GodotCheck moving_clearance -Headless
    Invoke-GodotCheck random_forest_view -Headless -UserArgs @('--random-forest')
    Invoke-GodotCheck domain_randomization -Headless
    Invoke-GodotCheck rotor_dynamics -Headless
    Invoke-GodotCheck domain_physics -Headless
    Invoke-GodotCheck battery_reserves -Headless
    Invoke-GodotCheck motion_diagnostics -Headless
    Invoke-GodotCheck forest_extent -Headless
    Invoke-GodotCheck map_geometry -Headless
    Invoke-GodotCheck observation_ages -Headless
    Invoke-GodotCheck onboard_partition -Headless
    Invoke-GodotCheck forest_suite -Headless
    Invoke-GodotCheck coverage_time_reward -Headless
    Invoke-GodotCheck frontier_credit -Headless
    Invoke-GodotCheck sensor_occlusion -Headless
    Invoke-GodotCheck individual_penalties -Headless
    Invoke-GodotCheck shared_arena -Headless -UserArgs @('--airsim_shared_arena')
    Invoke-GodotCheck avoidance -Headless
    Invoke-GodotCheck controller_learning -Headless
    Invoke-GodotCheck hud_input -Headless
    Invoke-GodotCheck edge_indicators -Headless
    Invoke-GodotCheck adjacent_conflicts -Headless
    Invoke-GodotCheck adjacent_bumper_timing -Headless
    Invoke-GodotCheck adjacent_boundary_swap -Headless
    Invoke-GodotCheck adjacent_joint_geometry -Headless
    Invoke-GodotCheck estimated_safety -Headless
    Invoke-GodotCheck recovery_planner -Headless
    Invoke-GodotCheck recovery_execution -Headless
    Invoke-GodotCheck recovery_monitored -Headless
    Invoke-GodotCheck landing_recovery -Headless
    Invoke-GodotCheck swarm_collisions -Headless
    Invoke-GodotCheck route_missions -Headless
    Invoke-PythonCheck python_integration -PythonArgs @('-u', 'training/check_env.py', '--godot_path', $GodotPath, '--port', "$Port")

    if ($Render) {
        Invoke-GodotCheck drone_visibility
        Invoke-GodotCheck patrol_render
        Invoke-GodotCheck sandbox
    }
    Write-Host "Project checks passed. Godot logs: $logDir"
} finally {
    $env:PYTHONPATH = $previousPythonPath
    Pop-Location
}
