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

function Invoke-GodotCheck([string]$Name, [switch]$Headless, [string[]]$UserArgs = @()) {
    $log = Join-Path $logDir "$Name.log"
    $godotArgs = @('--path', '.', '--script', "res://training/tests/$Name.gd", '--quit-after', 900,
        '--max-fps', 120, '--log-file', ('"{0}"' -f $log))
    if ($Headless) { $godotArgs += '--headless' }
    else { $godotArgs += @('--resolution', '1280x800') }
    $godotArgs += @('--', "--port=$Port") + $UserArgs
    $process = Start-Process -FilePath $GodotPath -WorkingDirectory $project -ArgumentList $godotArgs -WindowStyle Hidden -Wait -PassThru
    $lines = @(Get-Content -LiteralPath $log)
    if ($process.ExitCode -ne 0 -or $lines -match 'SCRIPT ERROR:' -or -not ($lines -match '^Passed ')) {
        $lines | Write-Host
        throw "Godot check failed: $Name (see $log)"
    }
    $lines -match '^Passed ' | Write-Host
}

Push-Location -LiteralPath $project
$previousPythonPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = $PSScriptRoot
    & $python -m unittest discover -s training/tests -p 'test_*.py'
    if ($LASTEXITCODE -ne 0) { throw 'Python unit tests failed.' }

    Invoke-GodotCheck grid_state -Headless
    Invoke-GodotCheck grid_navigation -Headless
    Invoke-GodotCheck forest_map -Headless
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
    Invoke-GodotCheck swarm_collisions -Headless
    Invoke-GodotCheck route_missions -Headless
    & $python -u training/check_env.py --godot_path $GodotPath --port $Port
    if ($LASTEXITCODE -ne 0) { throw 'Godot/Python integration checks failed.' }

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
