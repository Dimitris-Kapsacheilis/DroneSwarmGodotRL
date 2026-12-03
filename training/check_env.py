import numpy as np

from train_sb3 import METRIC_NAMES, build_parser, open_environment


def check_episode(args):
    with open_environment(args, ("--script", "res://training/tests/short_episode.gd")) as env:
        start = env.reset()["obs"]
        second_reset = env.reset()["obs"]
        assert env.num_envs == 3
        assert start.shape == (3, 275) and np.isfinite(start).all()
        assert env.action_space.shape == (60,)
        assert not np.array_equal(start[:, :3], second_reset[:, :3])

        # An action that repeats a single cell cannot form a full execution batch.
        hold = np.zeros((env.num_envs, *env.action_space.shape), dtype=np.float32)
        terminals = 0
        for _ in range(32):
            obs, rewards, dones, infos = env.step(hold)
            assert np.isfinite(obs["obs"]).all() and np.isfinite(rewards).all()
            if not dones.any():
                np.testing.assert_array_equal(obs["obs"][:, :3], second_reset[:, :3])
                continue

            assert dones.all()
            assert np.all(rewards < 0)
            assert np.all(obs["obs"][:, 7] == 1.0)
            for info in infos:
                assert set(METRIC_NAMES) <= info.keys()
                assert info["battery_depleted"] and not info["is_success"]
                terminal = info["terminal_observation"]["obs"]
                assert terminal.shape == (275,) and terminal[7] == 0.0
            second_reset = obs["obs"]
            terminals += 1
            if terminals == 2:
                return start
        raise AssertionError("Expected two complete episodes without a manual reset")


if __name__ == "__main__":
    parser = build_parser()
    args = parser.parse_args()
    if not args.godot_path or args.action_repeat != 1:
        parser.error("Provide --godot_path and use --action_repeat 1")
    first = check_episode(args)
    np.testing.assert_array_equal(first, check_episode(args))
    print("Passed seeded resets, idle position, and consecutive terminal transitions.")
