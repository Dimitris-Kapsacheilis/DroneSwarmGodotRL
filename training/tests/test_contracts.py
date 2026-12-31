import copy
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

from benchmark import apply_manifest, paired_statistics, validate_seed_splits
from freeze_benchmark import select_checkpoint
from checkpoints import save_model_atomically
from contracts import INTERFACE_FIELDS, make_contract, validate_contract


class FakeModel:
    num_timesteps = 12
    _n_updates = 3

    def __init__(self, index, fail=False):
        self._run_checkpoint_index = str(index)
        self.fail = fail

    def save(self, path):
        with ZipFile(path, "w") as archive:
            archive.writestr("data", "test")
        if self.fail:
            raise RuntimeError("interrupted")

    def get_vec_normalize_env(self):
        return None


class ContractTest(unittest.TestCase):
    def test_manifest_and_selection(self):
        manifest_path = Path(__file__).resolve().parents[1] / "experiments" / "patrol_v1.json"
        def arguments(split):
            return SimpleNamespace(manifest=manifest_path, split=split, mission=None, scenarios=None,
                episodes=None, max_episode_timesteps=None, action_repeat=None, speedup=None, nfz_training=None,
                action_mode=None, mpc_prediction_horizon=None, mpc_execution_steps=None, macro_actions=None,
                seeds=None, stochastic=False, legacy_contract=False, model=[])
        manifest = apply_manifest(arguments("selection"))
        with self.assertRaisesRegex(ValueError, "frozen"):
            apply_manifest(arguments("final"))
        args = arguments("selection")
        args.seeds = [42]
        with self.assertRaisesRegex(ValueError, "conflicts"):
            apply_manifest(args)
        manifest = dict(manifest, scenarios=["standard"], selection_seeds=[1, 2], final_seeds=[3])
        rows = [dict(checkpoint_sha256=digest, inference="deterministic", scenario="standard", seed=str(seed),
                     episode="1", layout_hash=str(seed), start_state_hash=str(seed),
                     checkpoint_decisions=decisions, patrol_window_heat_pct=score, time_limit="True")
                for digest, decisions, score in (("a", "10", "1"), ("b", "20", "2")) for seed in (1, 2)]
        self.assertEqual(select_checkpoint(manifest, rows), "b")
        with self.assertRaises(ValueError):
            select_checkpoint(manifest, rows[:-1])

    def test_equal_shapes_do_not_hide_schema_changes(self):
        world = dict.fromkeys(INTERFACE_FIELDS, 1)
        contract = make_contract([world], (440,), "actions", identify_source=False)
        changed = copy.deepcopy(contract)
        changed["interfaces"][0]["observation_schema"] = "different"
        with self.assertRaisesRegex(ValueError, "interfaces"):
            validate_contract(contract, changed)
        with self.assertRaisesRegex(ValueError, "unsupported"):
            validate_contract(None, contract)
        changed = copy.deepcopy(contract)
        changed["interfaces"][0]["simulation_speed"] = 4
        with self.assertRaises(ValueError):
            validate_contract(contract, changed)
        with self.assertRaises(ValueError):
            validate_contract(contract, changed, allow_render_speed=True)
        changed["interfaces"][0]["physics_ticks_per_second"] = 4
        validate_contract(contract, changed, allow_render_speed=True)

    def test_safety_modes_require_matching_resume_and_legacy_defaults(self):
        world = dict.fromkeys(INTERFACE_FIELDS, 1)
        legacy = make_contract([world], (138,), "actions", identify_source=False)
        old = copy.deepcopy(legacy)
        for key in ("adjacent_safety", "adjacent_geometry_version"):
            del old["interfaces"][0][key]
        legacy["interfaces"][0].update(adjacent_safety="legacy", adjacent_geometry_version="legacy")
        validate_contract(old, legacy)
        enforced = copy.deepcopy(legacy)
        enforced["interfaces"][0].update(adjacent_safety="enforce", adjacent_geometry_version="adjacent_joint_boxes_v1")
        with self.assertRaisesRegex(ValueError, "interfaces"):
            validate_contract(old, enforced)
        newer = copy.deepcopy(enforced)
        newer["interfaces"][0]["adjacent_geometry_version"] = "adjacent_joint_boxes_v2"
        with self.assertRaisesRegex(ValueError, "interfaces"):
            validate_contract(enforced, newer)

    def test_domain_version_is_checked_and_legacy_is_compatible(self):
        world = dict.fromkeys(INTERFACE_FIELDS, 1)
        world["domain_randomization_version"] = "exploratory_v1"
        current = make_contract([world], (138,), "actions", identify_source=False)
        old = copy.deepcopy(current)
        del old["interfaces"][0]["domain_randomization_version"]
        validate_contract(old, current)
        changed = copy.deepcopy(current)
        changed["interfaces"][0]["domain_randomization_version"] = "exploratory_v2"
        with self.assertRaisesRegex(ValueError, "interfaces"):
            validate_contract(current, changed)
        newer = copy.deepcopy(changed)
        newer["interfaces"][0]["domain_randomization_version"] = "exploratory_v3"
        with self.assertRaisesRegex(ValueError, "interfaces"):
            validate_contract(changed, newer)

    def test_interrupted_save_does_not_replace_or_index(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            index, path = root / "index.json", root / "model.zip"
            save_model_atomically(FakeModel(index), path)
            original, recorded = path.read_bytes(), index.read_bytes()
            with self.assertRaises(RuntimeError):
                save_model_atomically(FakeModel(index, fail=True), path)
            self.assertEqual(path.read_bytes(), original)
            self.assertEqual(index.read_bytes(), recorded)
            entry = json.loads(recorded)["checkpoints"][0]
            self.assertEqual(entry["decisions"], 12)
            self.assertEqual(entry["ppo_update_counter"], 3)

    def test_pairing_is_order_independent_and_rejects_bad_trials(self):
        rows = [dict(scenario="standard", seed=seed, episode=1, layout_hash="layout",
                     start_state_hash="start", score=seed) for seed in (1, 2)]
        reference = [dict(row, score=0) for row in reversed(rows)]
        self.assertEqual(paired_statistics(rows, reference, "score")["mean_difference"], 1.5)
        for invalid in (reference[:1], reference + reference[:1],
                        [dict(reference[0], layout_hash="other"), reference[1]]):
            with self.assertRaises(ValueError):
                paired_statistics(rows, invalid, "score")
        with self.assertRaises(ValueError):
            validate_seed_splits([1], [1])
