# Drone Swarm

A Godot 4.3 environment for training three drones to explore a shared 3D voxel grid. Each drone has an RL controller, and the swarm shares coverage and episode state.

- `scenes/swarm_test.tscn` is the main scene and contains the Godot RL Agents Sync node.
- `scenes/drone.tscn` attaches a Navigator and RL controller to each drone.
- `scripts/ai_controller_3d.gd` defines observations, trajectory actions, and rewards.
- `training/train_sb3.py` runs Stable-Baselines3 PPO with one shared policy.
- [Training setup](docs/training_setup.md) covers installation, a smoke run, and checkpoint replay.
- [RL interface](docs/rl_interface.md) describes the action space and episode contract.

Open `project.godot` in Godot 4.3. The addon is included. In a visible run, the HUD provides camera layout, drone camera, speed, and trail controls.

Use Git LFS when checking out model and texture assets. Verify third-party asset licenses before redistributing the project.
