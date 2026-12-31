# Task guides

Choose the guide closest to the change. Search the listed symbols before opening whole files. Follow links to adjacent guides when a contract crosses boundaries.

| Task | Guide |
| --- | --- |
| Observation features, dimensions, noise | [Observations](observations.md) |
| Collision prediction and filtering | [Safety](safety.md) |
| PPO, checkpoints and evaluation | [Training](training.md) |
| Flight, braking and recovery | [Navigation](navigation.md) |
| Coverage, patrol and route scoring | [Missions](missions.md) |

Use `training/Test-Project.ps1` for full regression checks. For a focused Godot fixture, run `& "$env:USERPROFILE\Documents\godot.exe" --headless --path . --script res://training/tests/<fixture>.gd` from the repository root. Replace the fixture name and check for its `Passed` message and script errors.
