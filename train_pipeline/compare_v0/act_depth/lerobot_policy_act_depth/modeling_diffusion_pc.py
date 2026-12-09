"""diffusion_pc: LeRobot's Diffusion Policy (U-Net, DDPM / DDIM), conditioned on the robot state, the wrist picture
(LeRobot's ResNet + spatial-softmax encoder) and the scene as a point cloud. The cloud goes through act_pc's patch
encoder (64 patch tokens + their position codes); the tokens are pooled (max + mean) into one vector per observation
step, which joins the condition next to the state and picture features. Everything else is LeRobot's Diffusion Policy.
"""
from collections import deque

import torch
from torch import Tensor, nn

from lerobot.policies.diffusion.modeling_diffusion import (DiffusionConditionalUnet1d, DiffusionModel,
                                                           DiffusionPolicy)
from lerobot.utils.constants import OBS_STATE

from .configuration_diffusion_pc import DiffusionPCConfig
from .modeling_act_pc import PatchEncoder


class DiffusionPCModel(DiffusionModel):
    def __init__(self, config: DiffusionPCConfig):
        super().__init__(config)
        self.pc_encoder = PatchEncoder(config, in_dims=6 if config.pc_use_color else 3)
        d = config.dim_model
        self.pc_pool = nn.Sequential(nn.Linear(2 * d, config.pc_feature_dim), nn.LayerNorm(config.pc_feature_dim))
        dim = config.robot_state_feature.shape[0] + config.pc_feature_dim
        if config.image_features:
            enc = self.rgb_encoder[0] if config.use_separate_rgb_encoder_per_camera else self.rgb_encoder
            dim += enc.feature_dim * len(config.image_features)
        if config.env_state_feature:
            dim += config.env_state_feature.shape[0]
        self.unet = DiffusionConditionalUnet1d(config, global_cond_dim=dim * config.n_obs_steps)

    def _prepare_global_conditioning(self, batch: dict[str, Tensor]) -> Tensor:
        cond = super()._prepare_global_conditioning(batch)                  # (B, s * (state + pictures))
        pc = batch[self.config.pc_key]                                      # (B, s, N, C)
        b, s = pc.shape[:2]
        tok, pos = self.pc_encoder(pc.flatten(0, 1))                        # (G, B*s, D) each
        x = tok + pos.to(tok.dtype)
        f = self.pc_pool(torch.cat([x.max(0).values, x.mean(0)], -1))       # (B*s, F)
        return torch.cat([cond, f.reshape(b, s * f.shape[-1]).to(cond.dtype)], -1)


class DiffusionPCPolicy(DiffusionPolicy):
    config_class = DiffusionPCConfig
    name = "diffusion_pc"

    def __init__(self, config: DiffusionPCConfig, **kwargs):
        if config.pc_key not in config.input_features:
            raise ValueError(f"diffusion_pc needs {config.pc_key} in the dataset (to_lerobot.py --pointcloud)")
        super().__init__(config, **kwargs)
        self.diffusion = DiffusionPCModel(config)
        self.reset()

    def reset(self):
        super().reset()
        self._queues[self.config.pc_key] = deque(maxlen=self.config.n_obs_steps)
