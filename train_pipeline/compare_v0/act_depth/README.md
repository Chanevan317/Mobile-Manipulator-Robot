# Depth-aware ACT and Diffusion Policy (policy comparison, 2026-12-07 .. 09)

Two variants of LeRobot's ACT that use the scene camera's depth in other ways than "a third picture".
Installed in `lerobot_env` as a LeRobot plugin (LeRobot finds packages named `lerobot_policy_*` by itself):

    conda activate lerobot_env
    pip install -e train_pipeline/compare_v0/act_depth

Then train with `--policy.type=act_rgbd` or `--policy.type=act_pc` (everything else as for `act`).

| Type | What the model sees | How |
|---|---|---|
| `act_rgbd` | scene colour + depth as ONE 4-channel picture, wrist colour | the ResNet-18's first layer takes 4 channels (colour weights from ImageNet, the depth channel starts as their mean); the wrist picture gets an empty depth channel. Dataset: the same as ACT with depth (scene, wrist, scene_depth pictures) |
| `act_pc` | scene as a point cloud (1024 points, x y z + colour, robot base frame), wrist colour | the cloud is cut into 64 patches of 32 points (the first 64 points of the farthest-point-sampled cloud are the patch centres); a small PointNet turns each patch into one token, a position code from the patch centre is added; the 64 tokens go into ACT's transformer next to the wrist picture's tokens. Dataset: `to_lerobot.py --pointcloud --cameras wrist` |

**Added 2026-12-09 (round 7, `../run_round7.sh`):**

| Type / option | What the model sees | How |
|---|---|---|
| `act_pc --policy.pc_use_color=false` | as `act_pc`, but the points' x y z only (no colour) | the patch encoder takes 3 values per point instead of 6 |
| `act_pc` on a dataset without the wrist picture | the scene's depth only (x y z points + the joints) | the point cloud counts as the picture input ACT needs; dataset `v0base_pc_nowrist` = `v0base_pc` with the wrist removed from its metadata |
| `diffusion_pc` | point cloud + wrist colour, like `act_pc` | LeRobot's Diffusion Policy (U-Net, DDIM); the cloud goes through `act_pc`'s patch encoder, its 64 tokens are pooled (max + mean) into one vector per observation step and join the condition next to the state and the wrist picture. Train with `--policy.type=diffusion_pc` (Diffusion options as for `diffusion`). The policy server makes a new cloud every step for it (it keeps the last 2 observations) |

Ideas from: the ACT fork with a 4-channel RGB-D backbone (github.com/leekwanreal/ACT_Code), and "Point Cloud Matters"
(arXiv 2402.02500, ACT with point-cloud encoders) / Point-MAE style patch tokens.
