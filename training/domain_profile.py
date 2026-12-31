"""Validate user-supplied synchronized empirical fleet profiles."""
from datetime import date
import hashlib
import json
from pathlib import Path

# Units and safe simulator bounds for supported scalar parameters.
FIELDS = {
    "radius_scale": ("ratio", 0.1, 2), "miss": ("probability", 0, 1),
    "false_hit": ("probability", 0, 1), "false_free": ("probability", 0, 1),
    "scan_period": ("ticks", 1, 60), "fov_scale": ("ratio", 0.1, 2),
    "localization_loss": ("probability", 0, 1), "localization_period": ("ticks", 1, 60),
    "link_delay": ("ticks", 0, 24), "link_loss": ("probability", 0, 1),
    "speed_scale": ("ratio", 0.1, 2), "acceleration": ("world_units/s^2", 1, 100000),
    "response_ticks": ("ticks", 0, 60), "energy_scale": ("ratio", 0.01, 10),
    "payload_scale": ("ratio", 0.01, 10), "temperature_scale": ("ratio", 0.01, 10),
    "acceleration_energy": ("ratio", 0, 10), "initial_charge": ("ratio", 0, 1),
    "battery_bias": ("ratio", -1, 1),
}


def validate_profile(path):
    raw = Path(path).read_bytes()
    profile = json.loads(raw)
    if profile.get("schema") != 1:
        raise ValueError("Unsupported empirical profile schema")
    for field in ("calibration_source", "validation_source", "valid_from", "valid_until", "reference_frame", "cadence"):
        if not isinstance(profile.get(field), str) or not profile[field].strip():
            raise ValueError(f"Missing profile metadata: {field}")
    if date.fromisoformat(profile["valid_until"]) < date.fromisoformat(profile["valid_from"]):
        raise ValueError("Profile validity interval is reversed")
    if profile["calibration_source"] == profile["validation_source"]:
        raise ValueError("Calibration and validation sources must differ")
    parameters = profile.get("parameters", {})
    rows = profile.get("rows", [])
    if not parameters or not rows:
        raise ValueError("Profile requires parameter metadata and synchronized rows")
    for key, meta in parameters.items():
        if key not in FIELDS or meta.get("unit") != FIELDS[key][0]:
            raise ValueError(f"Unsupported field or unit: {key}")
        for required in ("distribution", "reference_frame", "cadence", "correlations", "validity"):
            if not meta.get(required):
                raise ValueError(f"Missing {required} for {key}")
    for row in rows:
        vehicles = row.get("vehicles", [])
        if len(vehicles) != len(rows[0]["vehicles"]):
            raise ValueError("Vehicle count changed within a profile")
        if len(vehicles) < 3:
            raise ValueError("Each row must contain at least three vehicles")
        for vehicle in vehicles:
            if set(vehicle) != set(parameters):
                raise ValueError("Every vehicle must contain the declared parameters")
            for key, value in vehicle.items():
                _, low, high = FIELDS[key]
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
                    raise ValueError(f"Out-of-range value for {key}")
                if FIELDS[key][0] == "ticks" and int(value) != value:
                    raise ValueError(f"Integer ticks required for {key}")
    return hashlib.sha256(raw).hexdigest()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path)
    print(validate_profile(parser.parse_args().profile))
