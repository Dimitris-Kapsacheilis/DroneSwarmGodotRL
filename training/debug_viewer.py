"""Interactive rendered coverage viewer. No training or benchmark output."""
import argparse
import subprocess
import tkinter as tk
from tkinter import ttk
from types import SimpleNamespace

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.utils import check_for_correct_spaces

from checkpoints import load_normalized_env
from contracts import make_contract, validate_contract
from coverage_sweep import BoustrophedonCoverage
from evaluate import apply_recorded_options, predict_actions
from run_records import read_settings
from train_sb3 import ENV_OPTIONS, open_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', help='Training run directory')
    parser.add_argument('--model', help='Saved PPO checkpoint')
    parser.add_argument('--godot_path', required=True)
    parser.add_argument('--wildlife_only', action='store_true',
                        help='Open the standalone wildlife scene without a checkpoint')
    parser.add_argument('--inspection', action='store_true',
                        help='Inspect wildlife, scripted drones, grid and colliders without training')
    parser.add_argument('--seed', type=int, default=8000010)
    parser.add_argument('--policy_seed', type=int, default=19213)
    parser.add_argument('--port', type=int, default=49340)
    parser.add_argument('--speedup', type=int, default=1)
    args = parser.parse_args()
    from pathlib import Path
    if args.wildlife_only or args.inspection:
        project = Path(__file__).resolve().parents[1]
        subprocess.run([str(Path(args.godot_path).resolve()), '--path', str(project),
                        'res://scenes/wildlife_viewer.tscn', '--', f'--seed={args.seed}']
                       + (['--inspection'] if args.inspection else []),
                       check=True)
        return
    if not args.run or not args.model:
        parser.error('--run and --model are required unless --wildlife_only is used')
    worlds = read_settings(Path(args.run) / 'parameters.txt', 'Godot')['worlds']
    options = SimpleNamespace(**dict.fromkeys((*ENV_OPTIONS, 'speedup', 'action_repeat', 'macro_actions')))
    options.collision_penalty = None
    apply_recorded_options(options, worlds[0])
    options.scenario = worlds[0].get('scenario', 'forest')
    if options.mission != 'coverage' or options.action_mode != 'adjacent26':
        parser.error('This viewer requires an adjacent26 coverage run')
    options.godot_path, options.port, options.seed = args.godot_path, args.port, args.seed
    options.speedup, options.viz, options.n_parallel = args.speedup, True, 1
    options.airsim_bridge, options.airsim_url, options.env_path = False, None, None
    options.macro_actions = True
    # Leave map selection to the seed so the scene can be reset interactively.
    options.forest_profile = None
    torch.set_num_threads(1)
    model = PPO.load(args.model, device='cpu')
    root = tk.Tk()
    root.title('Coverage debug controls')
    mode = tk.StringVar(value='Boustrophedon')
    paused = tk.BooleanVar(value=False)
    status = tk.StringVar(value='Connecting to Godot…')
    reset_requested = [False]
    closing = [False]
    ttk.Label(root, text='Live controller').pack(padx=16, pady=(12, 4))
    for label in ('Boustrophedon', 'PPO deterministic', 'PPO sampled', 'Random'):
        ttk.Radiobutton(root, text=label, variable=mode, value=label).pack(anchor='w', padx=16)
    ttk.Checkbutton(root, text='Pause', variable=paused).pack(anchor='w', padx=16, pady=6)
    ttk.Button(root, text='Reset scene', command=lambda: reset_requested.__setitem__(0, True)).pack(pady=4)
    ttk.Label(root, textvariable=status).pack(padx=16, pady=(4, 12))
    root.protocol('WM_DELETE_WINDOW', lambda: closing.__setitem__(0, True))
    rng = np.random.default_rng(args.policy_seed)
    try:
        with open_environment(options) as raw_env:
            settings = raw_env.venv.get_run_settings()[0]
            current = make_contract([settings], raw_env.observation_space['obs'].shape, raw_env.action_space,
                                    identify_source=False)
            validate_contract(model.simulator_contract, current, allow_render_speed=True)
            env = load_normalized_env(args.model, raw_env, training=False)
            check_for_correct_spaces(env, model.observation_space, model.action_space)
            sweep = BoustrophedonCoverage(settings, env.num_envs)
            obs = env.reset()
            ready = np.ones(env.num_envs, dtype=bool)
            previous = mode.get()
            tick = 0
            while not closing[0]:
                root.update()
                if closing[0]:
                    break
                if reset_requested[0]:
                    obs = env.reset()
                    ready[:] = True
                    sweep.reset()
                    tick = 0
                    reset_requested[0] = False
                if mode.get() != previous:
                    if mode.get() == 'Boustrophedon':
                        sweep.resume_near(obs)
                    previous = mode.get()
                status.set(f'{mode.get()}  |  tick {tick}')
                if paused.get():
                    root.after(30)
                    continue
                if previous.startswith('PPO'):
                    action = predict_actions(model, obs, ready, env.action_space, previous == 'PPO deterministic')
                elif previous == 'Boustrophedon':
                    action = sweep.actions(obs, ready, env.action_space)
                else:
                    mask = obs['obs'][:, -27:] > 0.5
                    action = np.full((env.num_envs, 1), 6, dtype=np.int64)
                    for i in np.flatnonzero(ready):
                        choices = np.flatnonzero(mask[i])
                        if len(choices):
                            action[i, 0] = rng.choice(choices)
                obs, _, dones, infos = env.step(action)
                ready = np.array([info['decision_ready'] for info in infos], dtype=bool) | dones
                tick += 1
                if dones.all():
                    tick = 0
                    sweep.reset()
    finally:
        root.destroy()


if __name__ == '__main__':
    main()
