"""Shared SB3 policy for rolling, six-connected voxel trajectories."""

import torch
from torch import nn
from stable_baselines3.common.policies import MultiInputActorCriticPolicy


class TrajectoryPolicy(MultiInputActorCriticPolicy):
    """The GRU state lasts for one proposal. Physical memory is in the observation."""

    def _build(self, lr_schedule):
        self.horizon = len(self.action_space.nvec)
        if not (self.action_space.nvec == 6).all():
            raise ValueError("Expected one six-direction categorical action per waypoint")
        self._build_mlp_extractor()
        self.value_net = nn.Linear(self.mlp_extractor.latent_dim_vf, 1)
        width = 128
        self.initial_state = nn.Sequential(nn.Linear(self.mlp_extractor.latent_dim_pi, width), nn.Tanh())
        # Previous direction, accumulated displacement, previous plan entry, progress.
        self.decoder = nn.GRU(3 + 3 + 4 + 1, width, batch_first=True)
        self.action_net = nn.Linear(width, 6)
        nn.init.orthogonal_(self.action_net.weight, gain=0.01)
        nn.init.zeros_(self.action_net.bias)
        axes = torch.eye(3)
        self.register_buffer("directions", torch.stack((axes, -axes), dim=1).reshape(6, 3))
        self.register_buffer("progress", torch.arange(self.horizon).float().view(1, -1, 1) / self.horizon)
        self.optimizer = self.optimizer_class(self.parameters(), lr=lr_schedule(1), **self.optimizer_kwargs)

    def _context(self, obs):
        features = self.extract_features(obs)
        if self.share_features_extractor:
            actor, critic = self.mlp_extractor(features)
        else:
            actor = self.mlp_extractor.forward_actor(features[0])
            critic = self.mlp_extractor.forward_critic(features[1])
        # These exact discrete features must never be passed through VecNormalize.
        # SB3 casts Box inputs for the MLP, but the decoder also reads the
        # unprocessed Godot array, which may contain JSON doubles at inference.
        raw = obs["obs"].to(dtype=self.directions.dtype)
        n = self.horizon * 4
        plan = raw[:, -n:].reshape(-1, self.horizon, 4)
        room = (raw[:, -n-6:-n] * self.horizon).round()
        fixed = plan[:, :, 3] > 0.5
        tokens = (plan[:, :, :3] @ self.directions.T).argmax(-1)
        return self.initial_state(actor).unsqueeze(0), self.value_net(critic), plan, room, fixed, tokens

    def _logits(self, output, displacement, room):
        # Boundary distance along each signed axis, measured from the real voxel.
        blocked = (displacement @ self.directions.T) >= room[:, None, :]
        return self.action_net(output).masked_fill(blocked, -1e9)

    def forward(self, obs, deterministic=False):
        hidden, values, plan, room, fixed, tokens = self._context(obs)
        previous = plan.new_zeros((len(plan), 1, 3))
        displacement = torch.zeros_like(previous)
        progress = self.progress.expand(len(plan), -1, -1)
        actions, scores = [], []
        for i in range(self.horizon):
            inputs = torch.cat((previous, displacement / self.horizon, plan[:, i:i+1], progress[:, i:i+1]), -1)
            output, hidden = self.decoder(inputs, hidden)
            logits = self._logits(output, displacement, room).squeeze(1)
            # Gumbel-max samples a categorical without a host synchronization per waypoint.
            sampled = logits.argmax(-1) if deterministic else (logits - torch.empty_like(logits).exponential_().log()).argmax(-1)
            chosen = torch.where(fixed[:, i], tokens[:, i], sampled)
            score = logits.log_softmax(-1).gather(1, chosen[:, None]).squeeze(1)
            scores.append(score.masked_fill(fixed[:, i], 0))
            actions.append(chosen)
            previous = self.directions[chosen].unsqueeze(1)
            displacement = displacement + previous
        return torch.stack(actions, 1), values, torch.stack(scores, 1).sum(1)

    def _predict(self, observation, deterministic=False):
        return self.forward(observation, deterministic)[0]

    def evaluate_actions(self, obs, actions):
        # Teacher forcing evaluates the exact sampled prefix in a single batched GRU call.
        hidden, values, plan, room, fixed, tokens = self._context(obs)
        choices = torch.where(fixed, tokens, actions.long().reshape_as(tokens))
        previous = torch.cat((torch.zeros_like(plan[:, :1, :3]), self.directions[choices[:, :-1]]), 1)
        displacement = previous.cumsum(1)
        inputs = torch.cat((previous, displacement / self.horizon, plan, self.progress.expand(len(plan), -1, -1)), -1)
        output, _ = self.decoder(inputs, hidden)
        # Use the same log-softmax as sampling. Subtracting logsumexp from
        # large logits separately loses precision across a long sequence.
        scores = self._logits(output, displacement, room).log_softmax(-1)
        chosen = scores.gather(-1, choices.unsqueeze(-1)).squeeze(-1)
        log_prob = chosen.masked_fill(fixed, 0).sum(1)
        # Conditional entropy on sampled histories, averaged so the bonus is horizon independent.
        conditional = -(scores.exp() * scores).sum(-1)
        entropy = conditional.masked_fill(fixed, 0).sum(1) / (~fixed).sum(1).clamp_min(1)
        return values, log_prob, entropy
