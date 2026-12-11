"""act_pc: LeRobot's ACT, with the scene seen as a point cloud instead of pictures.

Input: observation.pointcloud (B, N, 6) = x y z in the robot's base frame (m) + r g b (0..1), farthest-point sampled
(pointcloud.fps_batch), so its first G points are an even spread over the cloud: they are the patch centres.
Each patch = the K nearest points to a centre, written relative to it. A small PointNet (shared MLP, max-pool, a second
MLP over [point, patch max], max-pool; as in Point-MAE / Point-BERT) makes one token per patch; a position code (MLP of
the centre) is added like ACT's picture position codes. The G point tokens join ACT's transformer input next to the
other cameras' picture tokens (here: the wrist) and the robot state. Everything else is ACT as it is.
"""
import einops
import torch
from torch import Tensor, nn

from lerobot.policies.act.modeling_act import ACT, ACTPolicy
from lerobot.utils.constants import ACTION, OBS_ENV_STATE, OBS_IMAGES, OBS_STATE

from .configuration_act_pc import ACTPCConfig
from .modeling_act_rgbd import _forward_with_images


class PatchEncoder(nn.Module):
    def __init__(self, cfg: ACTPCConfig, in_dims: int = 6, groups: int | None = None):
        super().__init__()
        self.G, self.K = groups or cfg.pc_groups, cfg.pc_group_size
        self.register_buffer("center", torch.tensor(cfg.pc_center, dtype=torch.float32))
        self.scale, self.local = cfg.pc_scale, cfg.pc_local_scale
        d = cfg.dim_model
        self.use_color = in_dims > 3
        self.color_flag = in_dims == 7          # modality dropout: r g b (zeroed when off) + a colour-present flag
        self.mlp1 = nn.Sequential(nn.Linear(in_dims, 128), nn.LayerNorm(128), nn.GELU(), nn.Linear(128, 256))
        self.mlp2 = nn.Sequential(nn.Linear(512, 512), nn.LayerNorm(512), nn.GELU(), nn.Linear(512, d))
        self.pos = nn.Sequential(nn.Linear(3, 128), nn.GELU(), nn.Linear(128, d))

    def forward(self, pc: Tensor, color_on: Tensor | None = None) -> tuple[Tensor, Tensor]:
        """pc (B, N, C) -> tokens (G, B, D), position codes (G, B, D). color_on (B,) bool: colour-flag models only."""
        pc = pc.float()
        xyz = pc[..., :3]
        centers = xyz[:, : self.G]                                            # (B, G, 3): FPS order
        idx = torch.cdist(centers, xyz).topk(self.K, dim=-1, largest=False).indices   # (B, G, K)
        grp = torch.gather(pc[:, None].expand(-1, self.G, -1, -1), 2,
                           idx[..., None].expand(-1, -1, -1, pc.shape[-1]))  # (B, G, K, C)
        rel = (grp[..., :3] - centers[:, :, None]) / self.local
        if self.color_flag:
            on = (torch.ones(pc.shape[0], device=pc.device) if color_on is None else color_on.float())[:, None, None, None]
            x = torch.cat([rel, grp[..., 3:6] * on, on.expand(*rel.shape[:-1], 1)], -1)
        else:
            x = torch.cat([rel, grp[..., 3:]], -1) if self.use_color else rel
        f = self.mlp1(x)                                                      # (B, G, K, 256)
        g = f.max(2, keepdim=True).values.expand(-1, -1, self.K, -1)
        tok = self.mlp2(torch.cat([f, g], -1)).max(2).values                  # (B, G, D)
        pos = self.pos((centers - self.center) / self.scale)                  # (B, G, D)
        return tok.transpose(0, 1), pos.transpose(0, 1)


class ACTPC(ACT):
    def __init__(self, config: ACTPCConfig):
        super().__init__(config)
        self.pc_encoder = PatchEncoder(config, in_dims=7 if config.drop_color > 0 else 6 if config.pc_use_color else 3)
        self.wpc_encoder = None
        if config.wpc_key in config.input_features:                          # wrist RGB-D cloud: its own patch encoder
            self.wpc_encoder = PatchEncoder(config, in_dims=self.pc_encoder.mlp1[0].in_features, groups=config.wpc_groups)
            self.wpc_type = nn.Parameter(torch.zeros(config.dim_model))       # tells its tokens from the scene's
            if config.drop_wrist_pc > 0:
                self.missing_wpc = nn.Parameter(torch.zeros(config.dim_model))
        if config.drop_wrist > 0:                                             # stands in for a left-out picture's tokens
            self.missing_img = nn.Parameter(torch.zeros(config.dim_model))

    def _keep(self, p: float, off: bool, b: int, device) -> Tensor:
        """(B,) bool: which samples keep this input (random in training, the off_* switch at test time)."""
        if self.training:
            return torch.rand(b, device=device) >= p
        return torch.full((b,), not off, dtype=torch.bool, device=device)

    def forward(self, batch: dict[str, Tensor]):
        """ACT.forward (LeRobot 0.6.1) with the point tokens added to the transformer encoder's input."""
        cfg = self.config
        batch_size = batch[OBS_STATE].shape[0]
        if cfg.use_vae and ACTION in batch and self.training:
            cls_embed = einops.repeat(self.vae_encoder_cls_embed.weight, "1 d -> b 1 d", b=batch_size)
            parts = [cls_embed]
            if cfg.robot_state_feature:
                parts.append(self.vae_encoder_robot_state_input_proj(batch[OBS_STATE]).unsqueeze(1))
            parts.append(self.vae_encoder_action_input_proj(batch[ACTION]))
            vae_in = torch.cat(parts, axis=1)
            pos_embed = self.vae_encoder_pos_enc.clone().detach()
            pad = torch.full((batch_size, 2 if cfg.robot_state_feature else 1), False, device=batch[OBS_STATE].device)
            key_padding_mask = torch.cat([pad, batch["action_is_pad"]], axis=1)
            cls_out = self.vae_encoder(vae_in.permute(1, 0, 2), pos_embed=pos_embed.permute(1, 0, 2),
                                       key_padding_mask=key_padding_mask)[0]
            params = self.vae_encoder_latent_output_proj(cls_out)
            mu, log_sigma_x2 = params[:, : cfg.latent_dim], params[:, cfg.latent_dim:]
            latent = mu + log_sigma_x2.div(2).exp() * torch.randn_like(mu)
        else:
            mu = log_sigma_x2 = None
            latent = torch.zeros([batch_size, cfg.latent_dim], dtype=torch.float32, device=batch[OBS_STATE].device)

        tokens = [self.encoder_latent_input_proj(latent)]
        pos = list(self.encoder_1d_feature_pos_embed.weight.unsqueeze(1))
        if cfg.robot_state_feature:
            tokens.append(self.encoder_robot_state_input_proj(batch[OBS_STATE]))
        if cfg.env_state_feature:
            tokens.append(self.encoder_env_state_input_proj(batch[OBS_ENV_STATE]))
        dev = batch[OBS_STATE].device
        img_on = self._keep(cfg.drop_wrist, cfg.off_wrist, batch_size, dev) if cfg.drop_wrist > 0 else None
        for img in batch.get(OBS_IMAGES, []):
            feat = self.backbone(img)["feature_map"]
            fpos = self.encoder_cam_feat_pos_embed(feat).to(dtype=feat.dtype)
            feat = self.encoder_img_feat_input_proj(feat)
            if img_on is not None:                                            # left-out picture -> "missing" tokens
                feat = torch.where(img_on[:, None, None, None], feat, self.missing_img.to(feat.dtype)[None, :, None, None])
            tokens.extend(list(einops.rearrange(feat, "b c h w -> (h w) b c")))
            pos.extend(list(einops.rearrange(fpos, "b c h w -> (h w) b c")))
        col_on = self._keep(cfg.drop_color, cfg.off_color, batch_size, dev) if cfg.drop_color > 0 else None
        ptok, ppos = self.pc_encoder(batch[cfg.pc_key], col_on)
        if self.wpc_encoder is not None:
            wtok, wpos = self.wpc_encoder(batch[cfg.wpc_key], col_on)
            wtok = wtok + self.wpc_type.to(wtok.dtype)
            if cfg.drop_wrist_pc > 0:
                w_on = self._keep(cfg.drop_wrist_pc, cfg.off_wrist_pc, batch_size, dev)
                wtok = torch.where(w_on[None, :, None], wtok, self.missing_wpc.to(wtok.dtype))
            ptok, ppos = torch.cat([ptok, wtok], 0), torch.cat([ppos, wpos], 0)
        tokens = torch.cat([torch.stack(tokens, 0), ptok.to(tokens[0].dtype)], 0)
        pos = torch.stack(pos, 0)                                             # (S, 1, D): the same for every sample
        pos = torch.cat([pos.expand(-1, batch_size, -1), ppos.to(pos.dtype)], 0)   # point codes differ per sample

        enc = self.encoder(tokens, pos_embed=pos)
        dec_in = torch.zeros((cfg.chunk_size, batch_size, cfg.dim_model), dtype=pos.dtype, device=pos.device)
        dec = self.decoder(dec_in, enc, encoder_pos_embed=pos, decoder_pos_embed=self.decoder_pos_embed.weight.unsqueeze(1))
        return self.action_head(dec.transpose(0, 1)), (mu, log_sigma_x2)


class ACTPCPolicy(ACTPolicy):
    config_class = ACTPCConfig
    name = "act_pc"

    def __init__(self, config: ACTPCConfig, **kwargs):
        super().__init__(config, **kwargs)
        if config.pc_key not in config.input_features:
            raise ValueError(f"act_pc needs {config.pc_key} in the dataset (to_lerobot.py --pointcloud)")
        self.model = ACTPC(config)

    def _images(self, batch):
        batch = dict(batch)
        batch[OBS_IMAGES] = [batch[k] for k in self.config.image_features]
        return batch

    @torch.no_grad()
    def predict_action_chunk(self, batch: dict[str, Tensor]) -> Tensor:
        self.eval()
        return self.model(self._images(batch))[0]

    def forward(self, batch: dict[str, Tensor]) -> tuple[Tensor, dict]:
        return _forward_with_images(self, self._images(batch))
