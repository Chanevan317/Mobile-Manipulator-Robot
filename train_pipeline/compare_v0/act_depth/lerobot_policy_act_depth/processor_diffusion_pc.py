"""Pre / post processing for diffusion_pc: Diffusion Policy's; the point cloud is NOT normalised (as act_pc)."""
from lerobot.processor import make_default_pre_post_processors


def make_diffusion_pc_pre_post_processors(config, dataset_stats=None):
    if dataset_stats is not None:
        dataset_stats = {k: v for k, v in dataset_stats.items() if k != config.pc_key}
    return make_default_pre_post_processors(config, dataset_stats)
