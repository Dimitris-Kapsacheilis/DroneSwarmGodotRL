"""Asynchronous decision collection with the standard SB3 PPO optimizer."""

from dataclasses import dataclass

import numpy as np
import torch
from gymnasium import spaces
from stable_baselines3 import PPO
from stable_baselines3.common.buffers import DictRolloutBuffer
from stable_baselines3.common.utils import obs_as_tensor


@dataclass(slots=True)
class Decision:
    obs: dict
    action: np.ndarray
    value: float
    log_prob: float
    reward: float = 0.0
    ticks: int = 0
    discount: float = 1.0

    def tick(self, reward, gamma):
        self.reward += self.discount * float(reward)
        self.discount *= gamma
        self.ticks += 1


def episode_advantages(decisions, gae_lambda):
    """Use gamma and lambda per sync tick. The episode cap is a finite horizon."""
    advantages = np.empty(len(decisions), dtype=np.float32)
    next_value = next_advantage = 0.0
    for index in reversed(range(len(decisions))):
        sample = decisions[index]
        delta = sample.reward + sample.discount * next_value - sample.value
        next_advantage = delta + sample.discount * gae_lambda ** sample.ticks * next_advantage
        advantages[index] = next_advantage
        next_value = sample.value
    return advantages


class MacroPPO(PPO):
    def collect_rollouts(self, env, callback, rollout_buffer, n_rollout_steps):
        self.policy.set_training_mode(False)
        callback.on_rollout_start()
        count = env.num_envs
        target = max(2, min(n_rollout_steps * count, self._total_timesteps - self.num_timesteps))
        ready = np.ones(count, dtype=bool)
        pending = [None] * count
        episode = [[] for _ in range(count)]
        trajectories = []
        collected = sync_ticks = 0

        while True:
            actions = self._choose_actions(ready, pending)
            self._last_obs, rewards, dones, infos = env.step(actions)
            sync_ticks += 1
            ready = np.array([info.get("decision_ready") is True for info in infos])
            if any("decision_ready" not in info for info in infos):
                raise RuntimeError("Godot did not send decision readiness. Enable macro actions in a current build.")
            if dones.any() != dones.all():
                raise RuntimeError("Macro PPO requires one shared world with simultaneous episode resets.")

            for index, sample in enumerate(pending):
                if sample is None:
                    raise RuntimeError(f"Drone {index} has no action to credit on this sync tick.")
                sample.tick(rewards[index], self.gamma)
                if ready[index] or dones[index]:
                    episode[index].append(sample)
                    pending[index] = None
                    collected += 1
                    self.num_timesteps += 1
            self._last_episode_starts = dones
            callback.update_locals(locals())
            if not callback.on_step():
                return False
            self._update_info_buffer(infos, dones)
            if dones.all():
                trajectories.extend(episode)
                if collected >= target:
                    break
                episode = [[] for _ in range(count)]
                ready.fill(True)

        self._load_decisions(trajectories)
        durations = [item.ticks for trajectory in trajectories for item in trajectory]
        self.logger.record("macro/sync_ticks", sync_ticks)
        self.logger.record("macro/decisions", collected)
        self.logger.record("macro/mean_duration_ticks", float(np.mean(durations)))
        self.logger.record("macro/max_duration_ticks", max(durations))
        self.logger.record("macro/skipped_busy_samples", count * sync_ticks - collected)
        callback.update_locals(locals())
        callback.on_rollout_end()
        return True

    def _choose_actions(self, ready, pending):
        space = self.action_space
        actions = np.zeros((len(ready), *space.shape), dtype=space.dtype)
        indices = np.flatnonzero(ready)
        if not len(indices):
            return actions
        states = {key: values[indices] for key, values in self._last_obs.items()}
        with torch.no_grad():
            sampled, values, log_probs = self.policy(obs_as_tensor(states, self.device))
        sampled = sampled.cpu().numpy()
        values = values.cpu().numpy().reshape(-1)
        log_probs = log_probs.cpu().numpy().reshape(-1)
        wire = sampled
        if isinstance(space, spaces.Box):
            wire = self.policy.unscale_action(sampled) if self.policy.squash_output else np.clip(sampled, space.low, space.high)
        actions[indices] = wire.reshape(actions[indices].shape)
        for row, index in enumerate(indices):
            pending[index] = Decision(
                {key: obs[row] for key, obs in states.items()}, sampled[row], float(values[row]), float(log_probs[row]),
            )
        return actions

    def _load_decisions(self, trajectories):
        flat = [item for trajectory in trajectories for item in trajectory]
        size = len(flat)
        buffer = DictRolloutBuffer(size, self.observation_space, self.action_space, self.device, n_envs=1)
        for key in buffer.observations:
            buffer.observations[key][:, 0] = np.stack([item.obs[key] for item in flat])
        buffer.actions[:, 0] = np.asarray([item.action for item in flat]).reshape(size, -1)
        buffer.rewards[:, 0] = [item.reward for item in flat]
        buffer.values[:, 0] = [item.value for item in flat]
        buffer.log_probs[:, 0] = [item.log_prob for item in flat]
        buffer.advantages[:, 0] = np.concatenate([episode_advantages(track, self.gae_lambda) for track in trajectories])
        buffer.returns = buffer.advantages + buffer.values
        buffer.pos = size
        buffer.full = True
        self.rollout_buffer = buffer
