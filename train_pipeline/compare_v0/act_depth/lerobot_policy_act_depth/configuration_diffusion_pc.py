"""diffusion_pc: LeRobot's Diffusion Policy with the scene seen as a point cloud (the same patch encoder as act_pc)."""
from dataclasses import dataclass, field

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.diffusion.configuration_diffusion import DiffusionConfig


@PreTrainedConfig.register_subclass("diffusion_pc")
@dataclass
class DiffusionPCConfig(DiffusionConfig):
    pc_key: str = "observation.pointcloud"       # (N, 6): x y z (m, robot base frame) + r g b (0..1), FPS order
    pc_groups: int = 64
    pc_group_size: int = 32
    pc_center: list = field(default_factory=lambda: [0.425, 0.13, 0.84])
    pc_scale: float = 0.35
    pc_local_scale: float = 0.05
    pc_crop: dict = field(default_factory=lambda: {"x": [0.05, 0.80], "y": [-0.20, 0.46], "z": [0.69, 1.00]})
    pc_use_color: bool = True
    dim_model: int = 256                          # patch token size (PatchEncoder)
    pc_feature_dim: int = 256                     # the cloud's share of the diffusion model's condition, per obs step

    def validate_features(self) -> None:
        if self.pc_key not in self.input_features:
            super().validate_features()
