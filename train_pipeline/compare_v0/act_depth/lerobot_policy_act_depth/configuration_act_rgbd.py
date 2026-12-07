"""act_rgbd: ACT with the scene colour picture and its depth picture fused into one 4-channel input."""
from dataclasses import dataclass

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.configuration_act import ACTConfig


@PreTrainedConfig.register_subclass("act_rgbd")
@dataclass
class ACTRGBDConfig(ACTConfig):
    # the colour picture that gets the depth as its 4th channel, and the depth picture (grey, common.depth_to_rgb)
    rgbd_color_key: str = "observation.images.scene"
    rgbd_depth_key: str = "observation.images.scene_depth"
