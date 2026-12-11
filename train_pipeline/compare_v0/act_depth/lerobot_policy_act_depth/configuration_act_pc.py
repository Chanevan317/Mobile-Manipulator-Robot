"""act_pc: ACT with the scene seen as a point cloud (patch tokens) instead of pictures."""
from dataclasses import dataclass, field

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.configuration_act import ACTConfig


@PreTrainedConfig.register_subclass("act_pc")
@dataclass
class ACTPCConfig(ACTConfig):
    pc_key: str = "observation.pointcloud"       # (N, 6): x y z (m, robot base frame) + r g b (0..1), farthest-point sampled
    pc_groups: int = 64                           # patches = the first pc_groups points (FPS order) as centres
    pc_group_size: int = 32                       # nearest points per patch
    pc_center: list = field(default_factory=lambda: [0.425, 0.13, 0.84])   # middle of the crop (m), for the position code
    pc_scale: float = 0.35                        # crop half-size (m)
    pc_local_scale: float = 0.05                  # patch size (m): points inside a patch are divided by this
    # the crop the clouds were made with (pointcloud.cloud), kept here so the policy server makes the same clouds
    pc_crop: dict = field(default_factory=lambda: {"x": [0.05, 0.80], "y": [-0.20, 0.46], "z": [0.69, 1.00]})
    # ablations (round 7, 2026-12-09): False = the points' colours are not used (x y z only)
    pc_use_color: bool = True
    # modality dropout (2026-12-11, act_pc_md): ONE model that works with parts of its input missing. Training leaves
    # out the pictures (here: the wrist) / the points' colours per sample with these probabilities; a left-out picture
    # becomes a learned "missing" token, left-out colours are zeroed and a 7th point channel says "colour present".
    drop_wrist: float = 0.0
    drop_color: float = 0.0
    # test time: switch a part off (only for a model trained with the matching drop_* > 0)
    off_wrist: bool = False
    off_color: bool = False
    # wrist RGB-D (2026-12-11, Gemini 305 sim trial): a second cloud from the wrist camera's depth, same base frame, its own
    # patch encoder + tokens; used only when the dataset has wpc_key. drop_ / off_wrist_pc as above (colour: shared switch)
    wpc_key: str = "observation.wrist_pointcloud"
    wpc_groups: int = 32
    drop_wrist_pc: float = 0.0
    off_wrist_pc: bool = False

    def validate_features(self) -> None:
        """ACT wants a picture or an env state; the point cloud counts too (depth-only ablation: no wrist picture)."""
        if self.pc_key not in self.input_features:
            super().validate_features()
