"""Pre / post processing for act_pc: ACT's (normalise, batch, device); the point cloud is NOT normalised per point
(its points have no fixed order), the model scales it itself."""
from lerobot.processor import make_default_pre_post_processors


def make_act_pc_pre_post_processors(config, dataset_stats=None):
    if dataset_stats is not None:
        dataset_stats = {k: v for k, v in dataset_stats.items()
                         if k not in (config.pc_key, getattr(config, 'wpc_key', None))}
    return make_default_pre_post_processors(config, dataset_stats, normalizer_device=config.device)
