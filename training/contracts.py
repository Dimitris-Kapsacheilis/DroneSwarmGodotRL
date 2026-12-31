"""Versioned simulator contracts and reproducibility identities."""
import hashlib
import platform
import subprocess
from pathlib import Path

CONTRACT_VERSION = 1
# Scenario, seed and initial free voxel count describe an experiment, not an interface.
INTERFACE_FIELDS = (
    "moving_obstacles", "moving_encounters", "obstacle_risk_weight", "domain_randomization_version", "battery_reserve_abort_threshold", "battery_reserve_mode",
    "adjacent_safety", "adjacent_geometry_version", "coordinated_frontiers", "individual_discovery_fraction",
    "teammate_collision_penalty",
    "observation_schema", "action_mode", "trajectory_encoding", "trajectory_waypoints",
    "trajectory_execution_waypoints", "trajectory_replan_steps", "macro_actions",
    "shared_episode", "agent_count", "action_repeat", "physics_ticks_per_second",
    "simulation_speed", "sensor_shape", "sensor_radius", "cone_length_voxels",
    "cone_fov_degrees", "grid_size", "cell_size", "flight_speed", "wind_mps", "world_units_per_meter",
    "mission", "heat_decay_seconds", "heat_distance_falloff", "heat_sample_seconds",
    "patrol_heat_reward_weight", "patrol_team_gain_reward_weight", "patrol_drone_gain_reward_weight",
    "patrol_revisit_reward_weight", "patrol_revisit_seconds", "nfz_training",
    "max_accepted_actions_per_drone",
    "peer_capacity", "peer_state_offset", "peer_plan_offset", "graph_observations",
    "mission_parameters",
    "observation_distance_scale", "obstacle_velocity_scale",
)


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def source_identity(root=None):
    root = Path(root or Path(__file__).resolve().parents[1])
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, stderr=subprocess.PIPE)
    try:
        revision = git("rev-parse", "HEAD").decode().strip()
        paths = git("ls-files", "-z", "--cached", "--others", "--exclude-standard",
                    "--", "scripts", "scenes", "assets", "addons", "tools/airsim",
                    "project.godot", "icon.svg", "export_presets.cfg")
        dirty = bool(git("status", "--porcelain"))
    except (OSError, subprocess.SubprocessError):
        return {"revision": None, "dirty": None, "source_sha256": None}
    digest = hashlib.sha256()
    for name in sorted(set(paths.split(b"\0")) - {b""}):
        relative = name.decode("utf-8", errors="surrogateescape")
        path = root / relative
        digest.update(name + b"\0")
        digest.update((sha256_file(path) if path.is_file() else "missing").encode() + b"\0")
    return {"revision": revision, "dirty": dirty, "source_sha256": digest.hexdigest()}


def make_contract(worlds, observation_shape, action_space, *, identify_source=True):
    interfaces = []
    for world in worlds:
        world = {"obstacle_risk_weight": 0.0, "obstacle_velocity_scale": 100.0, "moving_encounters": "off", **world}
        world = {"moving_obstacles": False, "moving_encounters": "off", "wind_mps": -1.0, "world_units_per_meter": 1.0, "domain_randomization_version": "exploratory_v1", "battery_reserve_abort_threshold": 0.0, "battery_reserve_mode": "abort", "adjacent_safety": "legacy", "adjacent_geometry_version": "legacy", "coordinated_frontiers": False, "individual_discovery_fraction": 0.0, **world}
        missing = [key for key in INTERFACE_FIELDS if key not in world]
        if missing:
            raise ValueError(f"Godot does not provide contract fields: {missing}. Use a current build.")
        interfaces.append({key: world[key] for key in INTERFACE_FIELDS})
    # Parallel worlds with identical interfaces share one policy contract.
    if interfaces and all(item == interfaces[0] for item in interfaces):
        interfaces = interfaces[:1]
    return {"version": CONTRACT_VERSION, "interfaces": interfaces,
            "observation_shape": list(observation_shape), "action_space": str(action_space),
            "worlds": worlds, "source": source_identity() if identify_source else None,
            "python": platform.python_version()}


def validate_contract(saved, current, *, allow_render_speed=False):
    if not isinstance(saved, dict) or saved.get("version") != CONTRACT_VERSION:
        raise ValueError("Missing or unsupported checkpoint contract. Legacy checkpoints require explicit legacy replay.")
    for key in ("interfaces", "observation_shape", "action_space"):
        before, after = saved.get(key), current.get(key)
        if key == "interfaces" and before:
            before = [{"moving_obstacles": False, "moving_encounters": "off", "wind_mps": -1.0, "world_units_per_meter": 1.0, "domain_randomization_version": "exploratory_v1", "battery_reserve_abort_threshold": 0.0, "battery_reserve_mode": "abort", "adjacent_safety": "legacy", "adjacent_geometry_version": "legacy", "coordinated_frontiers": False, "individual_discovery_fraction": 0.0, **item} for item in before]
        if key == "interfaces" and allow_render_speed and before and after:
            def without_equivalent_render_speed(world):
                result = dict(world)
                speed = result.pop("simulation_speed", None)
                ticks = result.pop("physics_ticks_per_second", None)
                if speed is None or not ticks:
                    raise ValueError("Missing simulation timing in checkpoint contract")
                result["simulation_seconds_per_physics_tick"] = float(speed) / ticks
                return result
            before = [without_equivalent_render_speed(world) for world in before]
            after = [without_equivalent_render_speed(world) for world in after]
        if before != after:
            if key == "interfaces" and before and after:
                fields = sorted(set(before[0]) | set(after[0]))
                differences = {field: (before[0].get(field), after[0].get(field))
                               for field in fields if before[0].get(field) != after[0].get(field)}
                raise ValueError(f"Checkpoint contract mismatch: {key}; saved/current fields: {differences}")
            raise ValueError(f"Checkpoint contract mismatch: {key}")
