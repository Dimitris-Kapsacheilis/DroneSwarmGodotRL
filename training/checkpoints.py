import pickle
import hashlib
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import sleep
from zipfile import ZipFile

from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.vec_env import VecNormalize
from contracts import sha256_file


NORMALIZATION_ENTRY = "vec_normalize.pkl"


def checkpoint_identity(path):
    with ZipFile(path) as archive:
        normalization = (hashlib.sha256(archive.read(NORMALIZATION_ENTRY)).hexdigest()
                         if NORMALIZATION_ENTRY in archive.namelist() else None)
    return {"sha256": sha256_file(path), "normalization_sha256": normalization}


def index_checkpoint(model, path):
    index = getattr(model, "_run_checkpoint_index", None)
    if not index:
        return
    index = Path(index)
    entries = json.loads(index.read_text(encoding="utf-8")) if index.exists() else {"version": 1, "checkpoints": []}
    entries["checkpoints"] = [entry for entry in entries["checkpoints"] if entry["path"] != str(path.resolve())]
    entries["checkpoints"].append({
        "path": str(path.resolve()), **checkpoint_identity(path),
        "decisions": int(model.num_timesteps), "ppo_update_counter": int(getattr(model, "_n_updates", 0)),
    })
    staged = index.with_suffix(".tmp")
    staged.write_text(json.dumps(entries, indent=2) + "\n", encoding="utf-8")
    os.replace(staged, index)


def save_model_atomically(model, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as temp:
        staged = Path(temp) / path.name
        model.save(staged)
        normalizer = model.get_vec_normalize_env()
        if normalizer is not None:
            with ZipFile(staged, "a") as archive:
                archive.writestr(NORMALIZATION_ENTRY, pickle.dumps(normalizer))
        for delay in (0.05, 0.1, 0.2, 0.4):
            try:
                staged.replace(path)
            except PermissionError:
                sleep(delay)
                continue
            index_checkpoint(model, path)
            return path
        fallback = path.with_stem(f"{path.stem}_{model.num_timesteps}_steps")
        staged.replace(fallback)
        index_checkpoint(model, fallback)
        print(f"Could not replace {path.name}. Kept the new snapshot at {fallback.resolve()}")
        return fallback


class AtomicCheckpointCallback(CheckpointCallback):
    def __init__(self, *args, every_decisions=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.every_decisions = every_decisions

    def _on_training_start(self):
        if self.every_decisions:
            self.last_bucket = self.num_timesteps // self.every_decisions

    def _on_step(self):
        if self.every_decisions:
            bucket = self.num_timesteps // self.every_decisions
            due = bucket > self.last_bucket
            self.last_bucket = bucket
        else:
            due = self.n_calls % self.save_freq == 0
        if due:
            save_model_atomically(self.model, Path(self._checkpoint_path(extension="zip")))
        return True


def load_normalized_env(path, env, *, training):
    path = Path(path)
    if not path.is_file() and path.suffix != ".zip":
        path = path.with_suffix(".zip")
    normalizer = None
    with ZipFile(path) as archive:
        if NORMALIZATION_ENTRY in archive.namelist():
            # Like an SB3 checkpoint, these statistics must come from a trusted run.
            with archive.open(NORMALIZATION_ENTRY) as data:
                normalizer = pickle.load(data)
    if normalizer is None:
        sidecar = path.with_name(f"{path.stem}_vec_normalize.pkl")
        if sidecar.is_file():
            with sidecar.open("rb") as data:
                normalizer = pickle.load(data)
        elif path.parent.name == "checkpoints" and (path.parent.parent / "tb_logs").is_dir():
            raise ValueError(f"{path.name} is from the old normalized trainer. Use its best or final model with matching statistics.")
    if normalizer is None:
        return env
    if not isinstance(normalizer, VecNormalize):
        raise ValueError("The checkpoint contains invalid VecNormalize statistics.")
    normalizer.set_venv(env)
    normalizer.training = training
    if not training:
        normalizer.norm_reward = False
    return normalizer
