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
    episode_start: bool = False

    def tick(self, reward, gamma):
        self.reward += self.discount * float(reward)
        self.discount *= gamma
        self.ticks += 1


def episode_advantages(decisions, gae_lambda, last_value=0.0):
    """GAE for one drone up to a true terminal or a bootstrapped boundary."""
    advantages = np.empty(len(decisions), dtype=np.float32)
    next_value = last_value
    next_advantage = 0.0
    for index in reversed(range(len(decisions))):
        sample = decisions[index]
        delta = sample.reward + sample.discount * next_value - sample.value
        next_advantage = delta + sample.discount * gae_lambda ** sample.ticks * next_advantage
        advantages[index] = next_advantage
        next_value = sample.value
    return advantages


class DecisionBuffer(DictRolloutBuffer):
    def get(self, batch_size=None):
        # Asynchronous rollouts need not divide evenly. SB3 skips advantage
        # normalization on a singleton, giving it a disproportionate update.
        if batch_size is not None:
            while batch_size < self.buffer_size and self.buffer_size % batch_size == 1:
                batch_size += 1
        return super().get(batch_size)


class MacroPPO(PPO):
    MAX_DRAIN_TICKS = 256

    def _setup_learn(self, total_timesteps, callback=None, reset_num_timesteps=True, tb_log_name="run",
                     progress_bar=False):
        if reset_num_timesteps or self._last_obs is None:
            self._macro_ready = None
        return super()._setup_learn(total_timesteps, callback, reset_num_timesteps, tb_log_name, progress_bar)
    def _update_current_progress_remaining(self, num_timesteps, total_timesteps):
        # Schedule the update at the start of its decision batch. A short run
        # can otherwise spend its only update at zero learning rate.
        super()._update_current_progress_remaining(num_timesteps - self.rollout_buffer.buffer_size, total_timesteps)

    @torch.no_grad()
    def _bootstrap_values(self, obs):
        return self.policy.predict_values(obs_as_tensor(obs, self.device)).cpu().numpy().reshape(-1)

    def _terminal_values(self, infos):
        # VecEnv has already reset. Only timeouts have a continuation value.
        values = np.zeros(len(infos), dtype=np.float32)
        indices = [i for i, info in enumerate(infos) if info.get("TimeLimit.truncated", False)]
        if indices:
            terminal = {
                key: np.stack([infos[i]["terminal_observation"][key] for i in indices])
                for key in self.observation_space.spaces
            }
            values[indices] = self._bootstrap_values(terminal)
        return values

    def collect_rollouts(self, env, callback, rollout_buffer, n_rollout_steps):
        self.policy.set_training_mode(False)
        callback.on_rollout_start()
        count = env.num_envs
        target = max(2, min(n_rollout_steps * count, self._total_timesteps - self.num_timesteps))
        previous_ready = getattr(self, "_macro_ready", None)
        ready = np.ones(count, dtype=bool) if previous_ready is None else previous_ready.copy()
        pending = [None] * count
        episode = [[] for _ in range(count)]
        trajectories = []
        collected = sync_ticks = 0
        active = np.ones(count, dtype=bool)
        drain_ticks = 0

        while True:
            actions = self._choose_actions(ready, pending)
            # Finished streams still need actions for the live simulation.
            # Those actions belong to the drain period and are not training samples.
            for index in np.flatnonzero(~active):
                pending[index] = None
            self._last_obs, rewards, dones, infos = env.step(actions)
            sync_ticks += 1
            if any("decision_ready" not in info for info in infos):
                raise RuntimeError("Godot did not send decision readiness. Enable macro actions in a current build.")
            ready = np.array([info["decision_ready"] for info in infos], dtype=bool)
            completed = ready | dones
            for index, sample in enumerate(pending):
                # A stream may still be executing an action from the previous
                # rollout's drain period. Wait for its next decision boundary.
                if not active[index] or sample is None:
                    continue
                sample.tick(rewards[index], self.gamma)
                if completed[index]:
                    episode[index].append(sample)
                    pending[index] = None
                    collected += 1
                    self.num_timesteps += 1
            self._last_episode_starts = dones
            callback.update_locals(locals())
            if not callback.on_step():
                return False
            self._update_info_buffer(infos, dones)
            if dones.any():
                terminal_values = self._terminal_values(infos)
                for index in np.flatnonzero(dones):
                    if episode[index]:
                        trajectories.append((episode[index], terminal_values[index]))
                    episode[index] = []
                ready[dones] = True
            if collected >= target:
                # Each stream closes at its own next decision boundary.
                values = self._bootstrap_values(self._last_obs)
                for index in np.flatnonzero(active & completed):
                    if episode[index]:
                        trajectories.append((episode[index], values[index]))
                    episode[index] = []
                    active[index] = False
                drain_ticks += 1
                if active.any() and drain_ticks >= self.MAX_DRAIN_TICKS:
                    # Discard an unfinished action and bootstrap at its start.
                    # Its partial reward must never be treated as a full action.
                    for index in np.flatnonzero(active):
                        if episode[index] and pending[index] is not None:
                            trajectories.append((episode[index], pending[index].value))
                        episode[index] = []
                        pending[index] = None
                        active[index] = False
                if not active.any():
                    self._macro_ready = ready.copy()
                    break

        rollout_buffer = self._load_decisions(trajectories)
        durations = [item.ticks for trajectory, _ in trajectories for item in trajectory]
        self.logger.record("macro/sync_ticks", sync_ticks)
        self.logger.record("macro/decisions", collected)
        self.logger.record("macro/mean_duration_ticks", float(np.mean(durations)))
        self.logger.record("macro/max_duration_ticks", max(durations))
        self.logger.record("macro/skipped_busy_samples", count * sync_ticks - collected)
        self.logger.record("macro/drain_ticks", drain_ticks)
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
                episode_start=bool(self._last_episode_starts[index]),
            )
        return actions

    def _load_decisions(self, trajectories):
        flat = [item for trajectory, _ in trajectories for item in trajectory]
        size = len(flat)
        buffer = DecisionBuffer(size, self.observation_space, self.action_space, self.device, n_envs=1,
                                gamma=self.gamma, gae_lambda=self.gae_lambda)
        for key in buffer.observations:
            buffer.observations[key][:, 0] = np.stack([item.obs[key] for item in flat])
        buffer.actions[:, 0] = np.asarray([item.action for item in flat]).reshape(size, -1)
        buffer.rewards[:, 0] = [item.reward for item in flat]
        buffer.episode_starts[:, 0] = [item.episode_start for item in flat]
        buffer.values[:, 0] = [item.value for item in flat]
        buffer.log_probs[:, 0] = [item.log_prob for item in flat]
        buffer.advantages[:, 0] = np.concatenate([
            episode_advantages(track, self.gae_lambda, last_value) for track, last_value in trajectories
        ])
        buffer.returns = buffer.advantages + buffer.values
        buffer.pos = size
        buffer.full = True
        self.rollout_buffer = buffer
        return buffer
