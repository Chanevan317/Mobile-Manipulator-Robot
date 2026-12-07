# Depth-aware ACT (policy comparison, 2026-12-07)

Two variants of LeRobot's ACT that use the scene camera's depth in other ways than "a third picture".
Installed in `lerobot_env` as a LeRobot plugin (LeRobot finds packages named `lerobot_policy_*` by itself):

    conda activate lerobot_env
    pip install -e train_pipeline/compare_v0/act_depth

Then train with `--policy.type=act_rgbd` or `--policy.type=act_pc` (everything else as for `act`).

| Type | What the model sees | How |
|---|---|---|
| `act_rgbd` | scene colour + depth as ONE 4-channel picture, wrist colour | the ResNet-18's first layer takes 4 channels (colour weights from ImageNet, the depth channel starts as their mean); the wrist picture gets an empty depth channel. Dataset: the same as ACT with depth (scene, wrist, scene_depth pictures) |
| `act_pc` | scene as a point cloud (1024 points, x y z + colour, robot base frame), wrist colour | the cloud is cut into 64 patches of 32 points (the first 64 points of the farthest-point-sampled cloud are the patch centres); a small PointNet turns each patch into one token, a position code from the patch centre is added; the 64 tokens go into ACT's transformer next to the wrist picture's tokens. Dataset: `to_lerobot.py --pointcloud --cameras wrist` |

Ideas from: the ACT fork with a 4-channel RGB-D backbone (github.com/leekwanreal/ACT_Code), and "Point Cloud Matters"
(arXiv 2402.02500, ACT with point-cloud encoders) / Point-MAE style patch tokens.
