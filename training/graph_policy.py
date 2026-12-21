"""Decentralized one-hop features for the rolling trajectory policy."""
import torch
from torch import nn
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor


class GraphFeaturesExtractor(BaseFeaturesExtractor):
    def __init__(self, observation_space, *, capacity, horizon, state_offset, plan_offset,
                 messages=True, width=64):
        size = observation_space["obs"].shape[0]
        mask_offset = size - 4 * horizon - 6 - capacity
        excluded = set(range(state_offset, state_offset + 8 * capacity))
        excluded.update(range(plan_offset, plan_offset + 4 * horizon * capacity))
        excluded.update(range(mask_offset, mask_offset + capacity))
        if min(excluded, default=-1) < 0 or len(excluded) != capacity * (8 + 4 * horizon + 1):
            raise ValueError("Invalid graph observation offsets")
        local = [i for i in range(size) if i not in excluded]
        super().__init__(observation_space, features_dim=len(local) + width + 1)
        self.capacity, self.horizon = capacity, horizon
        self.state_offset, self.plan_offset, self.mask_offset = state_offset, plan_offset, mask_offset
        self.messages, self.width = messages, width
        self.register_buffer("local_indices", torch.tensor(local, dtype=torch.long))
        self.edge = nn.Sequential(nn.Linear(8 + 4 * horizon, width), nn.Tanh(),
                                  nn.Linear(width, width), nn.Tanh())

    def forward(self, observations):
        raw = observations["obs"].float()
        batch, cap = raw.shape[0], self.capacity
        states = raw[:, self.state_offset:self.state_offset + 8 * cap].reshape(batch, cap, 8)
        plans = raw[:, self.plan_offset:self.plan_offset + 4 * self.horizon * cap].reshape(batch, cap, -1)
        mask = raw[:, self.mask_offset:self.mask_offset + cap] > 0.5
        count = mask.sum(1, keepdim=True)
        if self.messages:
            edges = torch.cat((states, plans), dim=-1).masked_fill(~mask.unsqueeze(-1), 0)
            encoded = self.edge(edges).masked_fill(~mask.unsqueeze(-1), 0)
            aggregate = encoded.sum(1) / count.clamp(min=1)
        else:
            aggregate = raw.new_zeros((batch, self.width))
        return torch.cat((raw.index_select(1, self.local_indices), aggregate, count.float() / cap), dim=1)
