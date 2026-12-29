"""Train DP3 or PocketDP3 (github.com/jhz1192/PocketDP3, Apache-2.0, ~/PocketDP3; env pocketdp3) on a shape_v0 zarr.

    conda activate pocketdp3
    python train_pipeline/shape_v0/train_dp3.py --model pocketdp3 --zarr train_pipeline/data/pc/shape_v0.zarr --out outputs/shape_v0/pdp3
    python train_pipeline/shape_v0/train_dp3.py --model dp3 ...

Their models, dataset, normalizer and EMA, unchanged; our own short loop (from compare_v0/train_pdp3.py). Points are
(x y z, is_target, is_other, from_wrist): the 3 labels go in as DP3's "colour" channels (use_pc_color, 6 inputs), so the
encoder sees the shape AND which points belong to the target. State / action 8 (6 arm joints, gripper, lift).
Settings for 30 fps: horizon 16, 2 observation steps, 8 actions executed per prediction, 10 DDIM steps.
dp3 = their dp3.yaml (ConditionalUnet1D 512 / 1024 / 2048, ~255 M); pocketdp3 = pocket_dp3.yaml, mlp_hidden_dim 128.
Augmentation each batch: 2 mm noise on x y z, 1-3 % of points dropped (the depth / mask noise is already in the zarr).
"""
import argparse, copy, json, math, os, sys, time
from pathlib import Path

import numpy as np
import torch

PDP3 = Path(os.environ.get('POCKETDP3', Path.home() / 'PocketDP3' / 'PocketDP3' / 'Pocket-3D-Diffusion-Policy'))
sys.path.insert(0, str(PDP3))
from omegaconf import OmegaConf                                         # noqa: E402
import hydra                                                            # noqa: E402

OmegaConf.register_new_resolver('eval', eval, replace=True)


def make_cfg(model='pocketdp3', horizon=16, n_obs=2, n_act=8, hidden=128, infer_steps=10, points=1024, dim=8):
    cfg = OmegaConf.load(PDP3 / 'pocket_diffusion_policy_3d' / 'config' / ('dp3.yaml' if model == 'dp3' else 'pocket_dp3.yaml'))
    if model == 'dp3':                                          # their dp3.yaml still names the original package
        cfg.policy._target_ = 'pocket_diffusion_policy_3d.policy.dp3.DP3'
        cfg.ema._target_ = 'pocket_diffusion_policy_3d.model.diffusion.ema_model.EMAModel'
    cfg.horizon, cfg.n_obs_steps, cfg.n_action_steps = horizon, n_obs, n_act
    shape_meta = {'obs': {'point_cloud': {'shape': [points, 6], 'type': 'point_cloud'},
                          'agent_pos': {'shape': [dim], 'type': 'low_dim'}},
                  'action': {'shape': [dim]}}
    cfg.task = OmegaConf.create({'name': 'shape_v0', 'shape_meta': shape_meta})
    cfg.shape_meta = shape_meta
    cfg.policy.shape_meta = shape_meta
    cfg.policy.horizon, cfg.policy.n_obs_steps, cfg.policy.n_action_steps = horizon, n_obs, n_act
    if model != 'dp3':
        cfg.policy.mlp_hidden_dim = hidden
    cfg.policy.num_inference_steps = infer_steps
    cfg.policy.use_pc_color = True                              # the 3 label channels
    cfg.policy.pointcloud_encoder_cfg.in_channels = 6
    cfg.policy.use_point_crop = False                           # already cropped (perturb.CROP)
    for k in ('defaults', 'multi_run', 'hydra', 'logging', 'checkpoint'):     # hydra-run keys (the 'now' resolver)
        cfg.pop(k, None)
    return cfg


# Smallest range the normalizer may use per dim (6 arm angles rad, gripper crank rad, lift m): near-constant dims would
# otherwise be stretched and a tiny closed-loop error becomes a state far outside the data (compare_v0 lesson, 2026-12-05).
MIN_RANGE = [0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.05]


def widen(norm):
    """Give agent_pos / action at least MIN_RANGE (same centre); x_n = x * scale + offset maps the range to [-1, 1]."""
    for k in ('agent_pos', 'action'):
        p = norm[k].params_dict
        with torch.no_grad():
            sc, of = p['scale'].data, p['offset'].data
            ctr = -of / sc
            rng = torch.maximum(2.0 / sc, torch.as_tensor(MIN_RANGE, dtype=sc.dtype))
            # dims the fit saw as constant (scale 1, offset 0) have no centre: take it from the data stats
            st = p['input_stats']
            const = (st['max'] - st['min']) < 1e-4
            ctr = torch.where(const, (st['max'] + st['min']) / 2, ctr)
            rng = torch.where(const, torch.as_tensor(MIN_RANGE, dtype=sc.dtype), rng)
            sc.copy_(2.0 / rng); of.copy_(-ctr * sc)


def build(cfg):
    return hydra.utils.instantiate(cfg.policy)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', choices=('dp3', 'pocketdp3'), default='pocketdp3')
    ap.add_argument('--zarr', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--steps', type=int, default=40000)
    ap.add_argument('--batch', type=int, default=128)
    ap.add_argument('--lr', type=float, default=1e-4)
    ap.add_argument('--save_every', type=int, default=10000)
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--seed', type=int, default=42)
    args = ap.parse_args()
    torch.manual_seed(args.seed); np.random.seed(args.seed)
    from pocket_diffusion_policy_3d.dataset.robot_dataset import RobotDataset
    from pocket_diffusion_policy_3d.model.diffusion.ema_model import EMAModel
    from pocket_diffusion_policy_3d.model.common.lr_scheduler import get_scheduler
    from pocket_diffusion_policy_3d.common.pytorch_util import dict_apply
    cfg = make_cfg(args.model)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    ds = RobotDataset(zarr_path=str(Path(args.zarr).resolve()), horizon=cfg.horizon, pad_before=cfg.n_obs_steps - 1,
                      pad_after=cfg.n_action_steps - 1, seed=0, val_ratio=0.02)
    val = ds.get_validation_dataset()
    dl = torch.utils.data.DataLoader(ds, batch_size=args.batch, shuffle=True, num_workers=args.workers, pin_memory=True,
                                     persistent_workers=True, drop_last=True)
    vdl = torch.utils.data.DataLoader(val, batch_size=args.batch, shuffle=False, num_workers=2)
    model = build(cfg); ema_model = copy.deepcopy(model)
    norm = ds.get_normalizer()
    widen(norm)
    model.set_normalizer(norm); ema_model.set_normalizer(norm)
    dev = torch.device('cuda')
    model.to(dev); ema_model.to(dev)
    ema = EMAModel(model=ema_model, **{k: v for k, v in OmegaConf.to_container(cfg.ema).items() if k != '_target_'})
    use_amp = args.model == 'dp3'
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, betas=(0.95, 0.999), eps=1e-8, weight_decay=1e-6)
    sched = get_scheduler('cosine', optimizer=opt, num_warmup_steps=500, num_training_steps=args.steps)
    print(f'train {len(ds)} samples, val {len(val)}; {sum(p.numel() for p in model.parameters()) / 1e6:.2f} M parameters; '
          f'{args.steps} steps of {args.batch}', flush=True)
    json.dump(OmegaConf.to_container(cfg, resolve=True), open(out / 'config.json', 'w'), indent=1)
    step, t0, losses = 0, time.time(), []

    def save(name):
        torch.save({'model': args.model, 'cfg': OmegaConf.to_container(cfg, resolve=True), 'state_dict': ema_model.state_dict(), 'step': step},
                   out / name)

    while step < args.steps:
        for batch in dl:
            batch = dict_apply(batch, lambda x: x.to(dev, non_blocking=True))
            pc = batch['obs']['point_cloud']
            pc[..., :3] += torch.randn_like(pc[..., :3]) * 0.002                     # depth noise
            drop = torch.rand(pc.shape[:-1], device=dev) < torch.empty(pc.shape[0], 1, 1, device=dev).uniform_(0.01, 0.03)
            keep_idx = torch.argsort(drop.float(), dim=-1)                          # holes: dropped points -> copies of kept ones
            first = torch.gather(pc, -2, keep_idx[..., :1, None].expand(-1, -1, -1, pc.shape[-1]))
            pc = torch.where(drop[..., None], first.expand_as(pc), pc)
            batch['obs']['point_cloud'] = pc
            with torch.autocast('cuda', dtype=torch.bfloat16, enabled=use_amp):
                loss, _ = model.compute_loss(batch)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step(); ema.step(model)
            losses.append(loss.item()); step += 1
            if step % 200 == 0:
                print(f'step {step}  loss {np.mean(losses[-200:]):.4f}  lr {sched.get_last_lr()[0]:.2e}  '
                      f'{step / (time.time() - t0):.1f} step/s', flush=True)
            if step % 5000 == 0 or step == args.steps:
                ema_model.eval()
                with torch.no_grad():
                    vl = [ema_model.compute_loss(dict_apply(b, lambda x: x.to(dev)))[0].item() for b in vdl]
                ema_model.train()
                print(f'step {step}  val loss (EMA) {np.mean(vl):.4f}', flush=True)
            if step % args.save_every == 0:
                save(f'step_{step:06d}.ckpt')
            if step >= args.steps:
                break
    save('last.ckpt')
    print(f'done: {step} steps in {(time.time() - t0) / 60:.1f} min -> {out}', flush=True)


if __name__ == '__main__':
    main()
