import csv
import json
from statistics import mean

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.callbacks import BaseCallback


ACTION_COUNTS = (
    "policy_decisions", "started_moves", "hold_actions", "busy_actions",
    "rejected_moves", "static_rejections", "dynamic_rejections", "safety_aborts",
)
ROUTE_METRICS = ("contact_fraction", "distance_error", "longest_loss", "reacquisition_seconds",
                 "formation_rms", "formation_worst", "formation_time", "minimum_separation")
EPISODE_STATE = (
    "episode_timesteps", "simulated_seconds",
    "coverage_pct", "patrol_heat_score", "patrol_heat_pct", "patrol_mean_heat_pct", "patrol_mean_cold_pct",
    "patrol_team_heat_gain", "patrol_revisit_events", "patrol_revisited_pct", "estimated_coverage_pct",
)
JOINT_WORLD_METRICS = (
    "joint_raw_conflicts", "joint_predicted_boxes", "joint_predicted_box_only",
    "joint_denied_same_cell", "joint_denied_center", "joint_denied_box", "joint_denied_box_only",
    "joint_denied_infeasible", "joint_observed_bumper_callbacks", "joint_proposed_denials",
    "joint_selected_moves", "joint_valid_requests", "joint_infeasible",
    "joint_deadlocks", "joint_differences", "joint_minimum_distance", "joint_ignored_transient_bumpers",
)
EPISODE_FIELDS = (
    "hit_wildlife", "wildlife_proximity_samples", "wildlife_min_clearance",
    "hit_moving_obstacle", "moving_obstacle_proximity_samples", "moving_obstacle_min_clearance",
    "agent_transitions", "world", "episode", "scenario", "mission", "action_mode",
    "termination_reason", "mean_drone_return", "domain_episode_record", "domain_geometry_record", "domain_diagnostics", "battery_min_ratio", "battery_reserve_breached", "battery_reserve_abort", "recovery_outcome", "recovery_ticks", "recovery_moves", "timed_command_drops", "timed_command_expirations", "timed_command_deliveries", "motion_safety_interventions", "command_acknowledgments", *EPISODE_STATE,
    *ACTION_COUNTS, *JOINT_WORLD_METRICS, "joint_denials_by_drone", "collision_event", "patrol_drone_heat_gains", "mean_drone_distance", "drone_distances", *ROUTE_METRICS, "layout_hash", "start_state_hash",
)


class TrainingDiagnostics(BaseCallback):
    def __init__(self, path, worlds, log_every, rollout_keys):
        super().__init__()
        self.path = path
        self.worlds = worlds
        self.log_every = log_every
        self.rollout_keys = rollout_keys
        self.episodes = [0] * len(worlds)

    def _on_training_start(self):
        with self.path.open("w", encoding="utf-8", newline="") as handle:
            csv.DictWriter(handle, fieldnames=EPISODE_FIELDS).writeheader()

    def _on_step(self):
        infos = self.locals["infos"]
        agents_per_world = len(infos) // len(self.worlds)
        for index, world in enumerate(self.worlds):
            group = infos[index * agents_per_world:(index + 1) * agents_per_world]
            if not all("episode" in info for info in group):
                continue
            if world.get("mission") == "patrol":
                for info in group:
                    # SB3's coverage success rate has no meaning in patrol.
                    info.pop("is_success", None)
            self.episodes[index] += 1
            self._write_episode(index, world, group)
        return True

    def _write_episode(self, index, world, group):
        first = group[0]
        row = dict(
            agent_transitions=self.num_timesteps, world=index + 1, episode=self.episodes[index],
            scenario=world.get("scenario", ""), mission=world.get("mission", ""),
            action_mode=world.get("action_mode", ""),
            termination_reason=first.get("termination_reason") or (
                "Time limit" if first.get("TimeLimit.truncated") else "Unspecified"
            ),
            mean_drone_return=mean(info["episode"]["r"] for info in group),
        )
        row.update({key: first.get(key, 0) for key in EPISODE_STATE})
        row["domain_episode_record"] = first.get("domain_episode_record", "")
        row["domain_geometry_record"] = first.get("domain_geometry_record", "")
        row["domain_diagnostics"] = first.get("domain_diagnostics", "")
        row["battery_min_ratio"] = min(info.get("battery_min_ratio", 1.0) for info in group)
        row["battery_reserve_breached"] = any(info.get("battery_reserve_breached", False) for info in group)
        row["battery_reserve_abort"] = any(info.get("battery_reserve_abort", False) for info in group)
        row["recovery_outcome"] = first.get("recovery_outcome", "")
        row["recovery_ticks"] = first.get("recovery_ticks", 0)
        row["recovery_moves"] = first.get("recovery_moves", 0)
        for key in ("timed_command_drops", "timed_command_expirations", "timed_command_deliveries", "motion_safety_interventions"):
            row[key] = sum(info.get(key, 0) for info in group)
        row.update({key: first.get(key, 0) for key in ROUTE_METRICS})
        row.update({key: first.get(key, "") for key in ("layout_hash", "start_state_hash")})
        row.update({key: sum(info.get(key, 0) for info in group) for key in ACTION_COUNTS})
        row["hit_wildlife"] = any(info.get("hit_wildlife", False) for info in group)
        row["wildlife_proximity_samples"] = sum(info.get("wildlife_proximity_samples", 0) for info in group)
        distances = [info["wildlife_min_clearance"] for info in group if info.get("wildlife_min_clearance", -1) >= 0]
        row["wildlife_min_clearance"] = min(distances, default=-1)
        row["hit_moving_obstacle"] = any(info.get("hit_moving_obstacle", False) for info in group)
        row["moving_obstacle_proximity_samples"] = sum(info.get("moving_obstacle_proximity_samples", 0) for info in group)
        moving_distances = [info["moving_obstacle_min_clearance"] for info in group if info.get("moving_obstacle_min_clearance", -1) >= 0]
        row["moving_obstacle_min_clearance"] = min(moving_distances, default=-1)
        row.update({key: first.get(key) for key in JOINT_WORLD_METRICS})
        row["command_acknowledgments"] = json.dumps([
            {"counts": info.get("timed_command_ack_counts", {}), "last": info.get("timed_command_last_ack", {}), "received": info.get("timed_command_received_ack", {}),
             "timeline": info.get("timed_command_timeline", {}),
             "return_delivered": info.get("timed_ack_delivered", 0), "return_lost": info.get("timed_ack_lost", 0),
             "return_pending": info.get("timed_ack_pending", 0), "return_timeouts": info.get("timed_ack_timeouts", 0)}
            for info in group
        ])
        row["joint_denials_by_drone"] = json.dumps([info.get("joint_denials", 0) for info in group])
        row["collision_event"] = json.dumps(first.get("collision_event", {}))
        gains = [info.get("patrol_drone_heat_gain", 0) for info in group]
        distances = [info.get("drone_distance", 0) for info in group]
        row["mean_drone_distance"] = mean(distances)
        row["drone_distances"] = json.dumps(distances)
        row["patrol_drone_heat_gains"] = json.dumps(gains)
        with self.path.open("a", encoding="utf-8", newline="") as handle:
            csv.DictWriter(handle, fieldnames=EPISODE_FIELDS).writerow(row)

        if self.log_every and self.episodes[index] % self.log_every == 0:
            parts = [
                f"[Episode {row['episode']} / world {row['world']}] {row['termination_reason']}",
                f"{row['episode_timesteps']} steps ({row['simulated_seconds']:.1f} s sim)",
                f"mean return {row['mean_drone_return']:.2f}",
            ]
            if row["mission"] == "patrol":
                parts.extend([
                    f"heat {row['patrol_heat_score']:.1f} ({row['patrol_heat_pct']:.2f}%)",
                    f"mean heat {row['patrol_mean_heat_pct']:.2f}%",
                    f"mean cold {row['patrol_mean_cold_pct']:.2f}%",
                    f"revisited {row['patrol_revisited_pct']:.2f}% ({row['patrol_revisit_events']} events)",
                    f"heat added {row['patrol_team_heat_gain']:.1f} (by drone: {', '.join(f'{gain:.1f}' for gain in gains)})",
                ])
            if row["mission"] == "following":
                parts.append(f"contact {row['contact_fraction']:.1%}, longest loss {row['longest_loss']:.2f}s")
            elif row["mission"] == "formation":
                parts.append(f"slot RMS {row['formation_rms']:.2f}, time in shape {row['formation_time']:.2f}s")
            else:
                parts.append(f"coverage {row['coverage_pct']:.2f}%")
            parts.extend([
                f"distance avg {row['mean_drone_distance']:.1f} (by drone: {', '.join(f'{d:.1f}' for d in distances)})",
                f"decisions {row['policy_decisions']}: {row['started_moves']} started, "
                f"{row['busy_actions']} busy, {row['hold_actions']} hold",
                f"rejections {row['rejected_moves']} ({row['static_rejections']} static, "
                f"{row['dynamic_rejections']} dynamic), aborts {row['safety_aborts']}",
            ])
            self.logger.log(" | ".join(parts))

    def _on_rollout_end(self):
        distances = [ep for ep in self.model.ep_info_buffer if "drone_distance" in ep]
        if distances:
            print(f"[Rollout] Avg distance covered: {mean(ep['drone_distance'] for ep in distances):.2f}", flush=True)
            for drone_id in sorted({int(ep["drone_id"]) for ep in distances if "drone_id" in ep}):
                values = [ep["drone_distance"] for ep in distances if ep.get("drone_id") == drone_id]
                self.logger.record(f"rollout/drone_{drone_id}_distance", mean(values))
            self.logger.record("rollout/avg_distance_covered", mean(ep["drone_distance"] for ep in distances))
        coverage = [episode["coverage_pct"] for episode in self.model.ep_info_buffer if "coverage_pct" in episode]
        if coverage:
            print(f"[Rollout] Recent completed episode coverage: {float(np.mean(coverage)):.2f}%", flush=True)
        # The reason is shared, but hit_nfz belongs only to the entering drone.
        # Counting individual flags alone reports 33% even if every trial fails.
        failures = [
            str(episode.get("termination_reason", "")).startswith("NFZ Violation") or episode["hit_nfz"]
            for episode in self.model.ep_info_buffer if "hit_nfz" in episode
        ]
        if failures:
            self.logger.record("rollout/nfz_violation_pct", 100.0 * float(np.mean(failures)))
        for key in self.rollout_keys:
            values = [episode[key] for episode in self.model.ep_info_buffer if key in episode]
            if values:
                self.logger.record(f"rollout/{key}", float(np.mean(values)))
        actions = self.model.rollout_buffer.actions
        space = self.model.action_space
        if isinstance(space, spaces.Box):
            clipped = (actions < space.low) | (actions > space.high)
            self.logger.record("actions/clipped_component_pct", 100.0 * float(clipped.mean()))
            self.logger.record("actions/clipped_first_xyz_pct", 100.0 * float(clipped[..., :3].mean()))
        else:
            count = int(space.n if isinstance(space, spaces.Discrete) else space.nvec[0])
            if self.worlds[0].get("action_mode") == "trajectory":
                # Locked moves were sampled on a previous decision. Separate
                # new commitments from the much longer tentative proposal.
                horizon = actions.shape[-1]
                committed = self.worlds[0]["trajectory_execution_waypoints"]
                obs = self.model.rollout_buffer.observations["obs"]
                free = obs[..., -4 * horizon + 3::4] <= 0.5
                fresh = actions[..., :committed][free[..., :committed]]
                self._log_directions("commit", fresh, count)
                actions = actions[free]
            adjacent = self.worlds[0].get("action_mode") == "adjacent26"
            self._log_directions("adjacent" if adjacent else "discrete", actions, count)
            if adjacent and actions.size:
                self.logger.record("actions/adjacent_hold_pct", 100.0 * float((actions == 6).mean()))

    def _log_directions(self, label, actions, count):
        if actions.size:
            for index in range(count):
                self.logger.record(f"actions/{label}_{index}_pct", 100.0 * float((actions == index).mean()),
                                   exclude=("stdout", "log"))

    def _on_training_end(self):
        if self.logger.name_to_value:
            self.logger.record("time/total_timesteps", self.num_timesteps)
            self.logger.dump(self.num_timesteps)
