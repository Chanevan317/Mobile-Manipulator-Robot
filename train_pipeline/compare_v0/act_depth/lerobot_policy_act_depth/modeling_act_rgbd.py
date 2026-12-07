"""act_rgbd: LeRobot's ACT, with the scene camera's colour and depth read together as one 4-channel picture.

ACT normally runs every camera picture through one shared ResNet-18. Here its first layer takes 4 channels: the 3 colour
weights stay the ImageNet ones, the new depth weights start as their mean (a common way to add depth to a pretrained
network). The scene picture gets the depth (channel 0 of the grey depth picture, already normalised by the preprocessor)
as its 4th channel; the other cameras (the wrist) get an empty 4th channel. So the model sees 2 pictures (scene RGB-D,
wrist RGB) instead of 3, and colour and depth of the same pixel are mixed from the very first layer.
"""
import torch
from torch import Tensor, nn

from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.utils.constants import OBS_IMAGES

from .configuration_act_rgbd import ACTRGBDConfig


def _four_channel_stem(conv: nn.Conv2d) -> nn.Conv2d:
    new = nn.Conv2d(4, conv.out_channels, conv.kernel_size, conv.stride, conv.padding, bias=conv.bias is not None)
    with torch.no_grad():
        new.weight[:, :3] = conv.weight
        new.weight[:, 3:] = conv.weight.mean(1, keepdim=True)
        if conv.bias is not None:
            new.bias.copy_(conv.bias)
    return new


class ACTRGBDPolicy(ACTPolicy):
    config_class = ACTRGBDConfig
    name = "act_rgbd"

    def __init__(self, config: ACTRGBDConfig, **kwargs):
        super().__init__(config, **kwargs)
        if config.rgbd_color_key not in config.image_features or config.rgbd_depth_key not in config.image_features:
            raise ValueError(f"act_rgbd needs both {config.rgbd_color_key} and {config.rgbd_depth_key} in the dataset")
        self.model.backbone.conv1 = _four_channel_stem(self.model.backbone.conv1)
        self.cams = [k for k in config.image_features if k != config.rgbd_depth_key]

    def _images(self, batch: dict[str, Tensor]) -> dict[str, Tensor]:
        c = self.config
        batch = dict(batch)
        out = []
        for key in self.cams:
            img = batch[key]
            extra = batch[c.rgbd_depth_key][:, :1] if key == c.rgbd_color_key else torch.zeros_like(img[:, :1])
            out.append(torch.cat([img, extra], 1))
        batch[OBS_IMAGES] = out
        return batch

    @torch.no_grad()
    def predict_action_chunk(self, batch: dict[str, Tensor]) -> Tensor:
        self.eval()
        return self.model(self._images(batch))[0]

    def forward(self, batch: dict[str, Tensor]) -> tuple[Tensor, dict]:
        # ACTPolicy.forward builds OBS_IMAGES from config.image_features (3 pictures): build ours instead, then let it
        # compute the loss with a config whose image list it can't use again (it only reads it to build OBS_IMAGES)
        batch = self._images(batch)
        return _forward_with_images(self, batch)


def _forward_with_images(policy: ACTPolicy, batch: dict[str, Tensor]) -> tuple[Tensor, dict]:
    """ACTPolicy.forward without its OBS_IMAGES step (batch[OBS_IMAGES] is already set)."""
    import torch.nn.functional as F
    from lerobot.utils.constants import ACTION

    actions_hat, (mu_hat, log_sigma_x2_hat) = policy.model(batch)
    abs_err = F.l1_loss(batch[ACTION], actions_hat, reduction="none")
    valid_mask = ~batch["action_is_pad"].unsqueeze(-1)
    num_valid = valid_mask.sum() * abs_err.shape[-1]
    l1_loss = (abs_err * valid_mask).sum() / num_valid.clamp_min(1)
    loss_dict = {"l1_loss": l1_loss.item()}
    if policy.config.use_vae and log_sigma_x2_hat is not None:
        mean_kld = (-0.5 * (1 + log_sigma_x2_hat - mu_hat.pow(2) - log_sigma_x2_hat.exp())).sum(-1).mean()
        loss_dict["kld_loss"] = mean_kld.item()
        loss = l1_loss + mean_kld * policy.config.kl_weight
    else:
        loss = l1_loss
    return loss, loss_dict
