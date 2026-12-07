"""Pre / post processing for act_rgbd: ACT's (normalise, batch, device)."""
from lerobot.processor import make_default_pre_post_processors


def make_act_rgbd_pre_post_processors(config, dataset_stats=None):

    return make_default_pre_post_processors(config, dataset_stats, normalizer_device=config.device)
