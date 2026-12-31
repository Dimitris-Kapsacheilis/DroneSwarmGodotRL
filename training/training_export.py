from pathlib import Path

import numpy as np
import torch
from gymnasium import spaces
from stable_baselines3 import PPO

def export_onnx(model: PPO, path: Path) -> None:
    from inspect import signature

    import onnxruntime
    from godot_rl.wrappers.onnx.stable_baselines_export import OnnxablePolicy

    policy = model.policy.to("cpu")
    exporter = OnnxablePolicy(
        obs_keys=["obs"],
        features_extractor=policy.features_extractor,
        mlp_extractor=policy.mlp_extractor,
        action_net=policy.action_net,
        value_net=policy.value_net,
    )
    normalizer = model.get_vec_normalize_env()
    if normalizer is not None and normalizer.norm_obs:
        class NormalizeAndPredict(torch.nn.Module):
            def __init__(self, base):
                super().__init__()
                self.base = base
                stats = normalizer.obs_rms["obs"]
                self.register_buffer("mean", torch.as_tensor(stats.mean, dtype=torch.float32))
                self.register_buffer("scale", torch.as_tensor(np.sqrt(stats.var + normalizer.epsilon), dtype=torch.float32))
                self.clip = normalizer.clip_obs

            def forward(self, obs, state_ins):
                normalized = ((obs[0] - self.mean) / self.scale).clamp(-self.clip, self.clip)
                return self.base([normalized], state_ins)

        exporter = NormalizeAndPredict(exporter)
    sample = torch.zeros(1, *model.observation_space["obs"].shape)
    # Godot RL Agents' ONNX runtime expects the opset-17 tensor interface.
    options = {"dynamo": False} if "dynamo" in signature(torch.onnx.export).parameters else {}
    torch.onnx.export(
        exporter,
        ([sample], torch.zeros(1)),
        str(path),
        opset_version=17,
        input_names=["obs", "state_ins"],
        output_names=["output", "state_outs"],
        dynamic_axes={name: {0: "batch_size"} for name in ("obs", "state_ins", "output", "state_outs")},
        **options,
    )
    inputs = np.random.default_rng(42).uniform(-1, 1, (4, *sample.shape[1:])).astype(np.float32)
    policy_obs = {"obs": inputs}
    if normalizer is not None and normalizer.norm_obs:
        policy_obs = normalizer.normalize_obs(policy_obs)
    expected, _ = model.predict(policy_obs, deterministic=True)
    session = onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    actions, _ = session.run(None, {"obs": inputs, "state_ins": np.zeros(4, dtype=np.float32)})
    if isinstance(model.action_space, spaces.Box):
        np.testing.assert_allclose(actions.clip(model.action_space.low, model.action_space.high), expected, atol=1e-5)
    else:
        np.testing.assert_array_equal(actions.argmax(axis=1).reshape(expected.shape), expected)


