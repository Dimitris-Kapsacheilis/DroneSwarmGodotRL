# Training Setup

## Install

Open the project once in Godot 4.3 so it can import the project assets. The main scene already contains the Godot RL Agents Sync node. Use Python 3.11 for the verified setup.

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r training\requirements.txt
```

## Run From Source

Pass the path to your Godot editor executable. This starts Godot headlessly and trains one PPO policy across the three drone controllers.

```powershell
.\.venv\Scripts\python.exe training\train_sb3.py --godot_path C:\path\to\godot.exe --n_steps 8 --timesteps 24 --save_model_path training\models\smoke.zip
```

For a longer run, omit `--n_steps 8` and set your training budget with `--timesteps`. Use a distinct `--experiment_name` and `--save_model_path` for each run. Stable-Baselines3 counts one transition per drone, so 24 timesteps correspond to eight shared simulation steps with three drones.

```powershell
.\.venv\Scripts\tensorboard.exe --logdir training\logs\sb3
```

## Replay And Check

```powershell
.\.venv\Scripts\python.exe training\train_sb3.py --godot_path C:\path\to\godot.exe --resume_model_path training\models\smoke.zip --inference --viz --timesteps 300
.\.venv\Scripts\python.exe training\check_env.py --godot_path C:\path\to\godot.exe
```

The regression check exercises seeded resets, idle flight, and consecutive terminal episodes. The smoke checkpoint verifies the training loop. Evaluate coverage and failure rates across several seeds before judging a policy.

## Other Launch Modes

- For editor training, start the Python trainer first with both executable flags omitted. Then press Play in Godot. The default editor connection uses port `11008`.
- For parallel worlds, export a fresh build and pass `--env_path` and `--n_parallel`. Keep the exported executable and its PCK together. Use a path without spaces when launching an export via the vendored Python wrapper.
- Use `--resume_model_path` by itself to continue training a checkpoint from this entrypoint. Optional ONNX export uses `--onnx_export_path`.
- The masked PPO scripts require a discrete action space. This scene exposes continuous trajectory actions.
