import json
import platform
import subprocess
from datetime import datetime
from importlib.metadata import version
from pathlib import Path
from uuid import uuid4


def create_run(base, name, args):
    timestamp = datetime.now().astimezone()
    directory = Path(base) / f"{Path(name).name}_{timestamp:%Y%m%d_%H%M%S}_{uuid4().hex[:6]}"
    directory.mkdir(parents=True)
    (directory / ".gdignore").touch()
    record = directory / "parameters.txt"
    revision = "unavailable"
    dirty = "unknown"
    try:
        project = Path(__file__).resolve().parents[1]
        result = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=project,
            capture_output=True, text=True, timeout=3, check=True,
        )
        revision = result.stdout.strip()
        status = subprocess.run(
            ["git", "status", "--porcelain"], cwd=project,
            capture_output=True, text=True, timeout=3, check=True,
        )
        dirty = "yes" if status.stdout else "no"
    except (OSError, subprocess.SubprocessError):
        pass
    with record.open("w", encoding="utf-8") as file:
        file.write(f"Started: {timestamp.isoformat()}\nGit revision: {revision}\nWorking tree modified: {dirty}\n")
        file.write(f"Python: {platform.python_version()}\nPlatform: {platform.platform()}\n")
        for package in ("godot-rl", "stable-baselines3", "torch", "numpy"):
            file.write(f"{package}: {version(package)}\n")
        try:
            driver = subprocess.check_output(
                ["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
                text=True, timeout=5, stderr=subprocess.DEVNULL,
            ).strip()
        except (OSError, subprocess.SubprocessError):
            driver = "unavailable"
        file.write(f"NVIDIA devices and drivers: {driver}\n")
    append_settings(record, "Launch parameters", vars(args))
    print(f"Run directory: {directory.resolve()}")
    return directory, record


def append_settings(record, section, settings):
    with record.open("a", encoding="utf-8") as file:
        file.write(f"\n[{section}]\n")
        for key, value in sorted(settings.items()):
            file.write(f"{key} = {json.dumps(value, default=str)}\n")


def read_settings(record, section):
    settings = {}
    active = False
    for line in Path(record).read_text(encoding="utf-8").splitlines():
        if line.startswith("[") and line.endswith("]"):
            active = line == f"[{section}]"
        elif active and line:
            key, _, value = line.partition(" = ")
            settings[key] = json.loads(value)
    return settings
