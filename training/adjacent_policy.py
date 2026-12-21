"""PPO policy for the adjacent26 static availability contract."""

import torch as th
from stable_baselines3.common.policies import MultiInputActorCriticPolicy


class AdjacentPolicy(MultiInputActorCriticPolicy):
    def _masked_distribution(self, latent_pi, obs):
        available = obs["obs"][:, -27:] > 0.5
        logits = self.action_net(latent_pi).masked_fill(~available, -1e8)
        return self.action_dist.proba_distribution(action_logits=logits)

    def forward(self, obs, deterministic=False):
        features = self.extract_features(obs)
        latent_pi, latent_vf = self.mlp_extractor(features)
        distribution = self._masked_distribution(latent_pi, obs)
        actions = distribution.get_actions(deterministic=deterministic)
        return (actions.reshape((-1, *self.action_space.shape)), self.value_net(latent_vf),
                distribution.log_prob(actions))

    def evaluate_actions(self, obs, actions):
        latent_pi, latent_vf = self.mlp_extractor(self.extract_features(obs))
        distribution = self._masked_distribution(latent_pi, obs)
        return self.value_net(latent_vf), distribution.log_prob(actions), distribution.entropy()

    def get_distribution(self, obs):
        features = self.extract_features(obs, self.pi_features_extractor)
        return self._masked_distribution(self.mlp_extractor.forward_actor(features), obs)
