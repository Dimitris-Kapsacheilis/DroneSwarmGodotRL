# Repository guidance

## Project

This is a Godot 4.3 simulation and Python reinforcement-learning project. The default training workflow uses shared PPO for three simulated drones, with coverage and patrol missions. Start with `README.md`, `docs/project_layout.md`, and `docs/rl_interface.md` for the current contracts.

## Long-term direction

- The project aims to develop graph-based multi-agent reinforcement learning (Graph MARL) for drone swarms. The current shared PPO workflow is a starting point.
- Planned missions include area patrol, area coverage, target following, and drone formations. Keep mission-specific behavior separate from reusable swarm and learning components.
- The end goal is deployment on real drones. The AirSim bridge is the intended final simulation integration path before deployment. Keep simulation validation, bridge compatibility, and real-world safety validation in view when changing interfaces.
- Record proposed milestones and implementation status in `ROADMAP.md`. Treat planned capabilities as goals until verified.
- Prioritize a reproducible PPO patrol benchmark and checkpoint evaluation before assessing Graph MARL improvements. Use trials long enough to measure revisits, matched baseline settings, and held-out seeds. Track heat, cold, survival, revisits, and rejected moves.
- Keep short smoke runs for integration checks. Record evidence of learning across checkpoints and unseen maps before claiming cooperative performance.

## Working in the repository

- Preserve existing uncommitted changes. Check `git status --short` before editing.
- Keep simulation and mission scoring in `scripts/`, scene configuration in `scenes/`, and training and evaluation logic in `training/`.
- Treat observation order, action meanings, timing, and checkpoint compatibility as linked contracts. Update the interface documentation and relevant tests when changing them.
- Use `training/Start-Patrol.ps1` for the standard patrol workflow and `training/Test-Patrol.ps1` for checkpoint evaluation. Keep run settings and metrics with checkpoints.
- Run `training/Test-Project.ps1` from PowerShell for regression checks. Supply `-GodotPath` if needed. Add `-Render` for visual checks when a graphical session is available.
- Keep generated runs and exports in their ignored output directories. Avoid treating historical root builds as current source.
- Document changes to workflows in `docs/` and keep `README.md` aligned. See `ROADMAP.md` for proposed priorities.

## Usage efficiency

- Choose a task guide from [docs/contexts/README.md](docs/contexts/README.md) before broad exploration. Guides link relevant symbols and targeted tests.

- Start with `README.md`, `docs/project_layout.md` and `docs/rl_interface.md` for current contracts. Read only the sections relevant to the task.
- Use the short `ROADMAP.md` for priorities. Its linked archive contains the detailed milestone plans and historical evidence. Open the relevant section when needed.
- Inspect targeted diffs and search for relevant symbols before reading large files. Keep test logs in `.godot/project_checks/` and inspect the failing log when a check fails.

- Prefer single-agent execution.
- Spawn subagents only when parallel execution provides a meaningful improvement in quality or completion time.
- Use `gpt-6-luna` with medium reasoning for subagents and swarms unless the user explicitly requests another model or effort. If unavailable, tell the user before substituting.
- Use a maximum of two subagents by default.
- Do not allow nested subagent delegation.
- Give each subagent a narrow, clearly defined scope.
- Avoid duplicate repository exploration.
- Reuse existing findings and implementation plans.
- Avoid unnecessary review and retry loops.
- Run targeted tests before full test suites.
- Escalate complex architectural decisions rather than repeatedly attempting unsuccessful solutions.
