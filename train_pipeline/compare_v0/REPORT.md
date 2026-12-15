# Policy comparison on scene_v0 (2026-12-04 .. 12-15)

**Short answer:** ACT for the whole move is the best here (30 / 30, and 20 / 20 outside the trained range, fastest).
SmolVLA is as good but much heavier. PocketDP3 is perfect inside the trained range but stalls outside it. Starting
with IK and handing over to a policy did not help; IK + ACT was the worst (12 / 30).
ACT does just as well without the depth picture (30 / 30, 20 / 20), so depth is not needed on this simple scene.
**Robot not at the same spot + real-camera depth noise (2026-12-07 .. 08):** the old models drop to 16 / 30 (no depth)
and 7 / 30 (with depth). Retrained on demos with the robot moved, every ACT version scores 27-28 / 30, with or without
depth, and better than our own planner (22 / 30). See "Robot moved + depth noise".
**Rigorous tests (2026-12-10 .. 11):** with clutter, a pushed milk, camera error and real-robot timing, the point-cloud
ACT **with colour and the wrist picture (`act_pc`) holds up best** (225 / 350); without the wrist picture it collapses
(162 / 350). A pushed milk is the weak point of all models. See "Rigorous tests".
**Re-plan + modality dropout (2026-12-11 .. 12):** predicting more often does not fix the push (and halves the base
score); training with the wrist / colour sometimes switched off (`act_pc_md`, 181 / 350) helps the push but fails in
clutter. **`act_pc` stays the best model.**
**Wrist camera only + no-depth model on the rigorous tests (2026-12-14 .. 15):** ACT from the wrist picture alone fails
(54 / 300: it drives into the milk). The no-depth ACT (`act_base_nodepth`, scene + wrist pictures) ties with `act_pc`
(192 vs 182 of 300): much better with a pushed milk (44 vs 19), much worse in clutter (17 vs 31). See "Wrist camera only".
All models ranked: "Ranking of all models"; every number in
`results_all.json` / `results_all.csv`.

**Question:** which way of controlling the arm picks the milk carton best: a learned policy for the whole move, or our
own IK for the first part with a learned policy for the grasp? Policies tried: ACT, PocketDP3 and SmolVLA.

## The test

- **Scene:** scene_v0, one shelf. The milk (`milk_b01`) stands alone on board 1. The robot stands still.
- **Task:** grasp the milk, lift it, pull it out of the shelf.
- **Each trial:** the milk is moved by up to +-3 cm and turned by up to +-15 deg. Lights, floor, camera tilt (40 +- 3 deg)
  and the other products also change (domain randomization).
- **Success:** the milk is more than 15 mm up and more than 50 mm out of the shelf, tilted less than 30 deg, held for
  1 s, and nothing else knocked over. The time limit for a policy is 30 s (25 s after an IK handover).
- **30 trials** per approach. The trials are the same for every approach (seed 1000) and none of them was in the training data.

## The data

- **215 demos** made by our planner (`record_sim.py --scene v0 --v0_layout compare --lift_out --depth --dr`). All 215
  were kept. That gives 70,626 frames at 30 fps (~11 s per demo).
- Every demo saves the scene camera (colour + depth), the wrist camera, the 7 joints and the command sent.
- **The same demos trained every policy.** Only the format differs:
  - ACT and SmolVLA: LeRobot dataset with 3 pictures: scene colour, wrist colour and the depth as a picture.
  - PocketDP3: the depth becomes a 3D point cloud (1024 points, robot frame, cut to the shelf area).
- **"IK +" versions** are trained only on the part of each demo after the handover. The handover is the moment the
  planner has brought the open hand to the ready pose, ~16 cm in front of the milk (frame 66). That leaves 56,436 frames.
- **The IK part at test time:** the scene camera finds the milk (OWLv2 + depth, ~6 mm error) and the planner moves the
  hand to the ready pose. Then the policy takes over.

## Results

| Approach | Success | Grasped | Policy time | Pulled out | Time per trial (all included) |
|---|---|---|---|---|---|
| **ACT only** | **30 / 30** | 30 / 30 | 9.3 s | 105 mm | 39 s |
| **PocketDP3 only** | **30 / 30** | 30 / 30 | 9.6 s | 159 mm | 64 s |
| **SmolVLA only** | **30 / 30** | 30 / 30 | 9.2 s | 105 mm | 43 s |
| IK + ACT | 12 / 30 | 12 / 30 (18 knocked over) | 18 s | 43 mm | 117 s |
| **IK + PocketDP3** | **29 / 30** | 29 / 30 | 8.4 s | 105 mm | 46 s |
| Planner, true milk position (reference) | 30 / 30 | 30 / 30 | n/a | | 13 s |
| Planner, camera finds the milk (reference) | 30 / 30 | 30 / 30 | n/a | | 26 s |

Extra tests:

| Test | Success | What it shows |
|---|---|---|
| IK + ACT, true milk position (no camera error) | 16 / 30 | The camera error is only a small part of the IK + ACT problem |
| IK handover (true position), then the **ACT-only** model | 15 / 15 | The handover pose is fine: the model trained on whole demos takes over from it without trouble |
| IK + ACT (true position), new plan every 10 steps instead of 100 | 11 / 15 | Re-planning more often helps a little (53 % -> 73 %), but does not fix it |
| IK + ACT (true position), the 20k-step checkpoint instead of 40k | 7 / 15 | Not a case of training too long |

"Grasped" means lifted and still upright. A milk knocked onto its side reads ~37 mm "up" in the sim (its origin is at
its bottom face), so the first IK + ACT logs said "grasped 30 / 30": wrong, now fixed in `eval_cmp.py`.

**Harder test** (to separate the approaches): the milk moved up to +-5 cm and turned up to +-25 deg, which is
**outside the training range** (+-3 cm / +-15 deg). 20 new trials (seed 2000), the same for everyone.

| Approach | Hard test | Failed trials |
|---|---|---|
| **ACT only** | **20 / 20** | |
| **SmolVLA only** | **20 / 20** | |
| PocketDP3 only | 17 / 20 | 1, 3, 19: the milk 42-46 mm to the side. The open jaws reach around the milk, then stop and never close |
| IK + PocketDP3 | 17 / 20 | the same 3 trials, same way |
| IK + ACT | 14 / 20 | 6 knocked over (5, 8, 11, 12, 18, 19) |
| Planner, camera (reference) | 14 / 20 | 2 out of IK reach, 4 turned too far for its grasp (jaw gap 75 mm on a 66 mm carton: it grasps across the corners) |

The policies beat our own planner here: they learned to adjust to the milk from the pictures, while the planner follows
its fixed grasp rules.

**Speed of one prediction** (RTX 5060 Ti, `predict_action_chunk`, 20 runs):

| Policy | One prediction | Size | Note |
|---|---|---|---|
| ACT | 14 ms for 100 actions | 52 M | |
| PocketDP3 | 24 ms for 16 actions (10 denoising steps) | 1.7 M | + ~120 ms per point cloud for our farthest-point sampling (a plain loop, not optimised) |
| SmolVLA | 237-253 ms for 50 actions | 450 M (1 GB GPU) | it runs all 50 (1.7 s at 30 fps) before the next prediction, so it keeps up, but it is the heaviest for a Jetson |
| ACT without the depth picture | 10 ms for 100 actions | 52 M (0.3 GB GPU) | one picture less to read |

"Time per trial" includes everything: the IK part, building point clouds, the scene reset. It is not a fair speed test
for the real robot. The policy time is the fair number.

## Training

| Policy | Size | Training | Time on the RTX 5060 Ti |
|---|---|---|---|
| ACT (ResNet-18, chunk 100) | ~52 M parameters | 40k steps, batch 32, bf16 | ~4 h each |
| PocketDP3 (DP3 encoder + mixer decoder, 10 DDIM steps) | 1.7 M parameters | 60k steps, batch 128 | 73-75 min each |
| SmolVLA (from `lerobot/smolvla_base`) | ~450 M parameters | 20k steps, batch 32 | 6.2 h (loss 0.030 at 2k -> 0.004 at 20k) |

The ACT training loss was lowest at ~15k steps (0.059), then rose to 0.08. The rise comes from the KL term. The
action error (L1) kept going down, from 0.026 to 0.015. PocketDP3's test-set loss ended at 0.0013 (full) and 0.0020 (from
the handover).

## Why (per approach)

### ACT only, SmolVLA only: 30 / 30 and 20 / 20
Both look at 3 pictures (scene colour, wrist colour, depth picture) and learned the whole move. The wrist camera sees
the milk between the jaws just before closing, so the grasp is steered by what the camera sees, not by where the arm
"should" be. That is why they also handle milk positions they never saw (hard test). SmolVLA is a big pretrained
vision-language model: on this one task it brings nothing ACT can't do, and it costs 18 x more time per prediction
and 1.5 x the training time. Its strength (following different text instructions, many tasks) was not tested here.

### PocketDP3 only, IK + PocketDP3: 30 / 30 and 29 / 30, but 17 / 20 on the hard test
It sees the scene only as 1024 points in the robot frame (from the depth) plus the joint values. It is tiny (1.7 M
parameters, 75 min training) and very precise inside the trained range. Outside it, the three trials with the milk
4+ cm to the side, it brought the open jaws around the milk and then waited: points in places it never saw, so it
never "decided" to close. It has no wrist camera in this setup (DP3 uses one point cloud). It was also the most
fragile to set up: with the plain normalizer it got 0 / 30 (bug 1 below).
IK + PocketDP3 behaves the same as PocketDP3 alone: the IK part only replaces the first ~2 s of an easy move. The 1
normal-test fail (trial 12) stopped the same way.

### IK + ACT: 12 / 30 (16 / 30 with the true milk position), 14 / 20 on the hard test
Every failure looks the same: in the first 2-4 s after the handover the jaws hit the side of the milk and it falls
over. What we ruled out, one test at a time:
- the camera's ~6 mm error: with the true position it is still 16 / 30;
- the handover pose: the ACT-only model, started from the same IK handover, did 15 / 15;
- the converted data: the handover dataset's first frames are exactly frame 66 of the full demos;
- running the 100-action chunk blind: re-planning every 10 actions only raised it to 11 / 15;
- training too long: the 20k-step checkpoint was worse (7 / 15).

What is left is the model itself. On its own training demos, the handover model already gets the first second of the
approach about 3 x less accurate at the shoulder than the ACT-only model (0.031 vs 0.010 rad on average). 0.03 rad
there is ~8 mm sideways at the jaws: enough to catch the carton's edge. Why it learned the start worse is not proven.
The likely reason is that every one of its episodes starts at a standing-still arm, so the first frames all look alike
and the model has little to tell them apart. The ACT-only model saw the same frames as the middle of a move.
PocketDP3 from the handover did not have this problem.

### The reference planner
With the true position it does 30 / 30. With the camera it also does 30 / 30, after bug 2 below was fixed. On the hard
test it fails where its fixed rules don't fit (6 / 20).

### Depth
Every approach uses the depth: PocketDP3 as its only view (point cloud), ACT and SmolVLA as a third picture, the IK
part to find the milk.

**Does ACT need the depth picture? No, not on this task** (checked 2026-12-06). A second ACT model was trained on the
same 215 demos with the same settings, but seeing only the scene and wrist pictures (`act_nodepth`):

| ACT model | Normal test | Hard test | Policy time | Max tilt (hard) | Training memory / step time |
|---|---|---|---|---|---|
| With depth picture (`act_full`) | 30 / 30 | 20 / 20 | 9.3 s | 4.7 deg | 10.1 GB / 0.34 s |
| Without depth picture (`act_nodepth`) | 30 / 30 | 20 / 20 | 9.3 s | 7.9 deg | 6.5 GB / 0.23 s |

Both models also ended training at the same loss (l1 0.014 vs 0.015). The one milk alone on a plain board is easy to
see in a colour picture, so the depth picture adds nothing here. Without it, training needs 35 % less memory and is
~1.5 x faster per step (part of that gap: `act_full` shared the GPU with PocketDP3 training), and the robot would not need a depth camera for ACT. Depth may still matter with clutter,
glass / shiny products or poor light, which this test does not have. (The SmolVLA depth check was not run: 6 h of
training for the same likely answer.)

## Robot moved + depth noise (2026-12-07 .. 08)

**Question:** after driving up to a shelf, the robot never stands at exactly the same spot. Does ACT still work, and
does depth help then, now with the noise of a real depth camera?

**Test:** the same 30 milk placements as the normal test (seed 1000), but the robot is put up to **+-5 cm and +-5 deg**
from its spot in every trial. Every depth picture the policies see carries **Gemini 2 noise** (`depth_noise.py`: grain,
wobble, steps, edge bands, shadows, holes, dark / shiny pixels), in training and in the test.

**New data:** 260 planner tries with the robot moved the same way (`run_base.sh`, seed 2); **207 kept** (66,410 frames).
The other 53 were out of the planner's reach. Same training settings as `act_full` (40k steps, batch 32).

**Depth-aware ACT versions** (new, a LeRobot plugin in `compare_v0/`):
- `act_rgbd`: the scene colour and depth as **one 4-channel picture** (+ wrist colour).
- `act_pc`: the scene as a **point cloud** in the robot frame, cut into patches, each patch one token (+ wrist colour).

| Model | Trained on | Success | Failed trials | Training memory / step time |
|---|---|---|---|---|
| Planner, camera finds the milk (reference) | | 22 / 30 | 3, 4, 13, 20, 25-28: no IK for the grasp | |
| Old ACT with depth picture (`act_full`) | robot always at the same spot, clean depth | **7 / 30** | 23 trials | |
| Old ACT without depth (`act_nodepth`) | the same | **16 / 30** | 14 trials | |
| **ACT with depth picture** (`act_base`) | robot moved, depth noise | **27 / 30** | 13, 20, 28 | 10.1 GB / 0.34 s |
| **ACT without depth** (`act_base_nodepth`) | the same | **27 / 30** | 13, 20, 28 | 6.5 GB / 0.23 s |
| **ACT RGB-D, 4-channel** (`act_rgbd`) | the same | **27 / 30** | 13, 25, 28 | 7.0 GB / 0.23 s |
| **ACT point cloud** (`act_pc`) | the same | **28 / 30** | 13, 28 | 4.2 GB / 0.15 s |

All four new models end training at the same loss (l1 0.016-0.017). Policy time per trial ~11 s (10.6 s for `act_pc`).

What this means:
- **Train with the robot moved.** The old models never saw the robot anywhere else, and fail half or more of the time.
  The old model with the depth picture fails worst: the noisy depth looks nothing like the clean depth it learned on.
- **Retrained, depth makes almost no difference.** 27, 27, 27 and 28 / 30. One trial is well inside chance on 30
  trials: this test can't tell the four apart.
- **The failures are the hardest placements, not a depth problem.** Trials 13 and 28 fail for every model. All the
  failed trials are ones where our planner found no grasp at all (the milk at the edge of the arm's reach, robot 4-7 cm
  off). In every failure the hand **knocks the milk onto its side** (tilt 90 deg); no other product falls.
- **The policies beat the planner again** (27-28 vs 22): the planner gives up when its fixed grasp is out of reach,
  the policies find another way to the milk.
- **`act_pc` is the cheapest to train** (4.2 GB, 2.2 x faster per step than with the depth picture) and scored best by one
  trial. It needs a depth camera and point-cloud code on the robot.

**Recommendation (unchanged):** ACT for the whole move. Record demos with the robot parked a little differently each
time (as it will be after driving). Depth is still not needed on this scene; with clutter, glass or shiny products the
point-cloud version (`act_pc`) is the one to try first.

## More trials + hard test, robot moved (2026-12-08, `evals_round6.sh`, `evals_round6c.sh`)

**Question:** the four models above tied at 27-28 / 30. With more trials, does one of them stand out?

**Tests:** the same four models, no retraining. Robot moved up to +-5 cm / +-5 deg, Gemini 2 depth noise, as above.
1. **100 trials** with new milk placements (seed 3000), the normal range (milk +-3 cm / +-15 deg).
2. **Hard 30:** milk +-5 cm / +-25 deg (outside the training range) AND the robot moved (seed 2000), + the planner.

| Model | 100 trials | Hard 30 | Training memory / step time |
|---|---|---|---|
| Planner, camera finds the milk (reference) | | 20 / 30 | |
| **ACT point cloud** (`act_pc`) | **90 / 100** | **29 / 30** | 4.2 GB / 0.15 s |
| ACT without depth (`act_base_nodepth`) | 87 / 100 | 28 / 30 | 6.5 GB / 0.23 s |
| ACT with depth picture (`act_base`) | 83 / 100 | 28 / 30 | 10.1 GB / 0.34 s |
| ACT RGB-D, 4-channel (`act_rgbd`) | 83 / 100 | 27 / 30 | 7.0 GB / 0.23 s |

Paired (the same 100 trials for every model):
- **Point cloud vs depth picture:** 8 trials where only `act_base` fails, 1 where only `act_pc` fails. Unlikely to be
  chance (sign test p ~ 0.04): **the point cloud is better than the depth picture.**
- **Point cloud vs no depth:** 5 vs 2 trials: still within chance. **No depth is as good as far as this test can tell.**
- **The depth picture hurts a little** (83 with depth as a picture or a 4th channel vs 87 without): the noisy depth
  through an image network trained on photos distracts more than it helps.
- **Every failure is the same:** the hand knocks the milk onto its side before the jaws close (tilt 90 deg, nothing
  else knocked). 6 placements fail for all four models, 6 for three: hard placements, not random slips.
- **Hard test:** every ACT 27-29 / 30 against the planner's 20 (it gives up when its fixed grasp is out of reach).

**Recommendation:** ACT for the whole move; **`act_pc` is the first choice** (best on both tests, the cheapest to
train), `act_base_nodepth` the fallback when no depth camera / calibration is available (equal within noise, simplest).
Drop the depth-picture versions. `act_pc` on the real robot needs the scene camera's pose calibrated to the robot
(hand-eye + the pitch servo angle) and depth aligned to colour (the Gemini 2 does that in hardware).

## Challengers to the point-cloud ACT (2026-12-09 .. 10, `run_round7.sh`)

**Question:** is there a policy worth trying against `act_pc`? And which parts of `act_pc` matter?

**New models**, all trained on the same 207 robot-moved demos and tested on the same trials as above (100 normal +
hard 30, robot moved, depth noise), so every trial can be compared one to one:
- `dp_color`: LeRobot **Diffusion Policy**, scene + wrist colour pictures, no depth.
- `dp_pc`: Diffusion Policy with `act_pc`'s point-cloud encoder + wrist colour.
- `act_pc_xyz`: `act_pc` with the points' **shape only** (x y z, no colour) + wrist colour.
- `act_pc_depthonly`: `act_pc` with x y z only and **no wrist picture**: the scene's depth is all it sees.

Diffusion: 60k steps, batch 32, 2 observation steps, 64-step plan of which 32 are run, 10 DDIM steps at test time.

| Model | 100 trials | Hard 30 | Training time | Test time per trial |
|---|---|---|---|---|
| Planner (reference) | | 20 / 30 | | |
| ACT point cloud (`act_pc`, round 6) | 90 / 100 | 29 / 30 | 1 h 50 | |
| **ACT point cloud, x y z only** (`act_pc_xyz`) | **90 / 100** | **30 / 30** | 1 h 47 | 53 s |
| **ACT point cloud only, no wrist** (`act_pc_depthonly`) | **92 / 100** | 28 / 30 | **34 min** | 47 s |
| Diffusion + point cloud (`dp_pc`) | 89 / 100 | 28 / 30 | 3 h 37 | 102 s |
| Diffusion, colour (`dp_color`) | 85 / 100 | 29 / 30 | 4 h 03 | 59 s |
| ACT without depth (`act_base_nodepth`, round 6) | 87 / 100 | 28 / 30 | 2 h 41 | |

Test time = the whole sim trial (rendering, point cloud, policy); the arm's own move takes ~9 s for every model.
`dp_pc` is slow because it makes a new point cloud at every step (ACT makes one per 100-step chunk).

Paired against `act_pc` on the 100 trials (trials where only one of the two fails):
- `act_pc_xyz` 3 vs 3, `act_pc_depthonly` 0 vs 2, `dp_pc` 3 vs 2: **the same as `act_pc`.**
- `dp_color` 6 vs 1 (p ~ 0.12): probably a little worse, like ACT without depth (5 vs 2). Not proven on 100 trials.
- Hard 30: every model fails 0-2 trials, no difference can be seen.

What this means:
- **The points' colour is not needed.** Shape alone did as well (90 / 100, 30 / 30). On the real robot this is easier:
  no colour-to-depth alignment, and colour changes with the light while shape does not.
- **The wrist picture was not needed on this task** (92 / 100 without it), and without it training is 3 x faster
  (34 min). Keep the wrist camera anyway: with clutter, look-alike products or a slipping grip it is the only close view.
- **Diffusion Policy brings nothing here.** Same success as ACT with the same inputs, but 2 x longer training, and
  `dp_pc` 2 x slower to run. ACT stays.
- **Failures are the same as before:** the hand knocks the milk onto its side before the jaws close (tilt 90 deg).
  5 placements fail for all 8 models and 75 / 100 pass for all 8: the hard placements, not the model, decide most
  failures. Only `dp_pc` had two other failures: once it stopped in front of the milk without touching it, once it
  held the milk 22 mm up but never pulled it out; both ran into the 30 s limit (hesitation, a known Diffusion habit).

**Recommendation:** ACT with the point cloud stays the first choice; use **`act_pc_xyz` (shape only + wrist colour)**
as the default from now on: best on both tests, no colour needed in the cloud, same cost as `act_pc`.
`act_pc_depthonly` is the cheap option if the wrist camera is ever dropped. Diffusion Policy: not worth it on this task.

## Rigorous tests of the three point-cloud ACT models (2026-12-10 .. 11, `run_rigorous.sh`)

**Question:** round 7 could not tell `act_pc`, `act_pc_xyz` and `act_pc_depthonly` apart. Which one holds up when
things get harder? No retraining: the same models as round 7, 7 tests x 50 trials each, seed 4000. Every trial has the
robot moved +-5 cm / +-5 deg and Gemini 2 depth noise, as in round 6 / 7.

| Test | What changes |
|---|---|
| base | nothing more (new placements, not the round 7 ones) |
| clutter | a product on each side of the milk on its board; touching one = fail |
| camerr | the scene camera pose given to the policy is off by up to 1 cm / 1.5 deg per axis (hand-eye calibration error) |
| push | the milk is pushed 2.5 cm along the board (+ up to 1.25 cm in / out, +-10 deg) 1 s after the start |
| realrobot | every action lands 2 control steps (67 ms) late + joint calibration error up to 1 deg (lift 2 mm) |
| far | milk +-5 cm / +-25 deg and robot +-8 cm / +-8 deg: outside the training range on both |
| all | clutter + camerr + push + realrobot together |

Every test except `far` uses the same 50 milk / robot placements as `base`, so each trial pairs with its base trial.
`far` has its own placements, the same for all three models.

**Successes out of 50 (change from base):**

| Test | `act_pc` | `act_pc_xyz` | `act_pc_depthonly` |
|---|---|---|---|
| base | 44 | 44 | 45 |
| clutter | 31 (-13) | 24 (-20) | **3 (-42)** |
| camerr | 43 (-1) | 40 (-4) | 37 (-8) |
| push | 19 (-25) | 19 (-25) | 25 (-20) |
| realrobot | 35 (-9) | **38 (-6)** | **16 (-29)** |
| far | 34 (-10) | 31 (-13) | 32 (-13) |
| all | **19 (-25)** | 11 (-33) | 4 (-41) |
| Total (summary only) | **225 / 350** | 207 / 350 | 162 / 350 |

**Paired against base** (trials that passed in base and failed in the test / the other way round; exact McNemar p):

| Test | `act_pc` | `act_pc_xyz` | `act_pc_depthonly` |
|---|---|---|---|
| clutter | 13 / 0 (p 0.0002) | 20 / 0 (p < 0.0001) | 42 / 0 (p < 0.0001) |
| camerr | 1 / 0 (p 1, no effect) | 4 / 0 (p 0.12) | 8 / 0 (p 0.008) |
| push | 29 / 4 (p < 0.0001) | 29 / 4 (p < 0.0001) | 24 / 4 (p 0.0002) |
| realrobot | 9 / 0 (p 0.004) | 7 / 1 (p 0.07) | 29 / 0 (p < 0.0001) |
| all | 27 / 2 (p < 0.0001) | 33 / 0 (p < 0.0001) | 41 / 0 (p < 0.0001) |

**Paired between the models** (trials only the first passes : only the second passes):

| Test | `act_pc` vs `xyz` | `act_pc` vs `depthonly` | `xyz` vs `depthonly` |
|---|---|---|---|
| base | 0 : 0 | 0 : 1 | 0 : 1 |
| clutter | 12 : 5 (p 0.14) | 30 : 2 (p < 0.0001) | 21 : 0 (p < 0.0001) |
| camerr | 3 : 0 (p 0.25) | 6 : 0 (p 0.03) | 4 : 1 (p 0.38) |
| push | 3 : 3 | 4 : 10 (p 0.18) | 4 : 10 (p 0.18) |
| realrobot | 1 : 4 (p 0.38) | 20 : 1 (p < 0.0001) | 23 : 1 (p < 0.0001) |
| far | 4 : 1 (p 0.38) | 3 : 1 (p 0.62) | 0 : 1 |
| all | 14 : 6 (p 0.12) | 19 : 4 (p 0.003) | 8 : 1 (p 0.04) |
| All tests but base, pooled | **37 : 19 (p 0.02)** | **82 : 18 (p < 0.0001)** | **60 : 14 (p < 0.0001)** |

**Why they fail:** almost always the same way as before: the hand tips the milk over before the jaws close (tilt ~90
deg). In clutter and all, the hand also knocks the ketchup next to the milk (`act_pc` 19 / 19 clutter failures,
`depthonly` 46 / 47). Only a handful of other failures: dropped (4), held but not pulled out (12, all in `all`),
stopped short (11, mostly `depthonly` in realrobot).

What this means:
- **The wrist camera matters once things get harder.** Without it (`act_pc_depthonly`) the model is as good on the
  easy test (45 / 50) but collapses with neighbours on the board (3 / 50), with a 67 ms delay and joint error (16 / 50)
  and with everything together (4 / 50). Round 7's "not needed on this task" was only true for the easy scene.
- **The points' colour helps a little in clutter.** `act_pc` beats `act_pc_xyz` 12 : 5 in clutter and 14 : 6 in all;
  pooled over every hard test 37 : 19 (p 0.02). Each test alone is not proven; together it is. The colour probably
  helps it tell the milk from the ketchup next to it.
- **Camera calibration error barely matters** for the two models with the wrist camera (-1 / -4): the wrist picture
  corrects the last centimetres. Without it, -8.
- **A pushed milk is the weak point of all three** (19-25 / 50). ACT plays a 100-step chunk (3.3 s) without looking
  again, so a push 1 s in goes unseen until the next chunk, when the hand is already at the old spot. Likely fix
  without retraining: re-plan every 10-20 steps or use temporal ensembling. Not tested yet.
- **Far placements:** 31-34 / 50 for all three, no difference between the models. Failures depend on where the robot
  stands: robot moved toward the shelf by more than ~4 cm passes ~3 / 15, robot further back ~22 / 24. Too close to
  the shelf is outside what the demos showed.
- **Real-robot delay + joint error** cost 6-9 trials with the wrist camera. Expect at least that on the real robot.

**Recommendation (changes round 7's):** use **`act_pc` (point cloud with colour + wrist picture)** as the default:
best total (225 / 350), best in clutter and in all, never clearly worse than `act_pc_xyz`. `act_pc_xyz` stays a close
second (use it if aligning colour to depth on the real camera is a problem). **Drop `act_pc_depthonly`**: it fails
with clutter and with real-robot timing. Next: re-plan more often against pushes, then demos with neighbours on the
board for clutter.

## Re-plan test (2026-12-11, `run_replan.sh`)

`act_pc` with a new 100-step prediction every 10 steps (0.33 s) instead of playing the whole chunk, on the rigorous
placements:

| Test | Every 100 steps | Every 10 steps | Every 20 steps |
|---|---|---|---|
| push | 19 / 50 | 20 / 50 | 8 / 18 (stopped early) |
| base | 44 / 50 | **24 / 50** | |

Re-planning does not catch the pushed milk, and it **halves the normal score**: the model switches between slightly
different plans and the hand hesitates or knocks the milk. Keep the full chunk. Pushes need demos where the milk moves
and the hand follows it (recovery demos), not more frequent predictions.

## Modality dropout `act_pc_md` (2026-12-11 .. 12, `MODELS=act_pc_md run_rigorous.sh`)

`act_pc` trained so that in 30 % of the samples the wrist picture is blanked and in 30 % the points' colour is
removed (`drop_wrist` / `drop_color` 0.3; idea: one model that survives a missing wrist camera or bad colour). Same 7
rigorous tests:

| Test | `act_pc` | `act_pc_md` | Only one succeeded (act_pc : md) |
|---|---|---|---|
| base | 44 | 43 | 1 : 0 |
| clutter | **31** | 3 | 30 : 2 (p < 0.001) |
| camerr | **43** | 34 | 9 : 0 (p 0.004) |
| push | 19 | **28** | 4 : 13 (p 0.05) |
| realrobot | **35** | 19 | 18 : 2 (p < 0.001) |
| far | 34 | 35 | 3 : 4 |
| all | 19 | 19 | 8 : 8 |
| **Total** | **225 / 350** | 181 / 350 | pooled (no base) **72 : 29** |

Dropout made the model lean on the scene cloud alone: it collapses in clutter the same way as `act_pc_depthonly`
(it hits the ketchup next to the milk) and handles delay / camera error worse. Its one gain is the push (28): with less
trust in the wrist view it finds a moved milk again more often. Not kept; the off_wrist / off_color test runs were not
done (no point after this result).

## Wrist camera only, and the no-depth model on the rigorous tests (2026-12-14 .. 15, `run_wrist.sh`)

**Question:** the first real-arm test will have only the wrist camera (no scene camera yet). Can ACT pick the milk
from the wrist picture alone? And how does the best model without a depth camera (`act_base_nodepth`, never run on
the rigorous tests) hold up?

`act_wrist` = ACT trained like `act_base_nodepth` (40k steps, 1 h 33, loss 0.085, 3.6 GB) on the same 207 demos, with
the scene picture removed (`data/lerobot/v0base_wrist`: wrist video + joints only). Both models ran the rigorous tests
of the previous sections, except `camerr` (these models get no scene camera pose, so a pose error can't affect them):
6 tests x 50, seed 4000, **the same milk / robot placements as `act_pc`**, so every trial pairs with `act_pc`'s.

**Successes out of 50:**

| Test | `act_wrist` (wrist only) | `act_base_nodepth` (scene + wrist RGB) | `act_pc` (from "Rigorous tests") |
|---|---|---|---|
| base | **4** | **46** | 44 |
| clutter | 7 | 17 | **31** |
| push | 8 | **44** | 19 |
| realrobot | 10 | **43** | 35 |
| far | 8 | 30 | **34** |
| all | 17 | 12 | **19** |
| Total of these 6 | **54 / 300** | **192 / 300** | 182 / 300 |

**Paired, `act_base_nodepth` vs `act_pc`** (trials only the first passes : only the second passes, exact McNemar p):
base 2 : 0, clutter 5 : 19 (p 0.007), **push 25 : 0 (p < 0.0001)**, realrobot 10 : 2 (p 0.04), far 1 : 5 (p 0.22),
all 8 : 15 (p 0.21). Without base: 49 : 41, a tie overall, with clearly different strengths.

**Wrist camera alone does not work (54 / 300).** It never grasped the milk in base (0 of 46 failures had the milk in
the jaws): the hand drives into the carton and tips it over (39 of 46 failures), then stands still until the 30 s
time-out. From one close-up view it can't judge how far the milk is, so it never slows down before contact. Its odd
`all` score (17, better than its base 4, p 0.004) is not understood; with almost every trial failing, a few changed
starting conditions (the push, the delayed actions) seem to land it on the milk by chance. **For the real arm: the
wrist camera alone is not enough; add the scene camera before training a whole-move policy.**

**`act_base_nodepth` is as good as `act_pc` overall, but not in the same places:**
- **Pushed milk: 44 vs 19.** It loses almost nothing when the milk is moved after the start (base 46 -> 44), while
  every point-cloud model fell to ~20. The scene picture is read again with every new action chunk; the point-cloud
  models seem to hold on to where the milk was.
- **Real-robot timing: 43 vs 35** (p 0.04): late actions and joint error hurt it less.
- **Clutter: 17 vs 31.** It hits the products next to the milk (25 of its 33 clutter failures touched one): a flat
  picture does not show how close the neighbours are; the cloud does.
- **Everything together (`all`): 12 vs 19**, because clutter is part of it.
- Its failures are almost all the milk tipped over (as for every model).

**What this changes:** `act_pc` stays the pick when products stand close together (shelves); `act_base_nodepth` is the
better pick when things move and needs no depth camera. A model that is good at both is still missing (ideas: the
cloud + picture together on the scene, or recovery demos for the push).

## Ranking of all models (2026-12-14, updated 2026-12-15)

The models did not all run the same tests: every round dropped the weaker ones and made the test harder. The rank goes
by the hardest test a model reached, then by its score there.

| Rank | Model | Type | Inputs | Best evidence | Verdict |
|---|---|---|---|---|---|
| **1** | **`act_pc`** | ACT + point-cloud encoder | scene cloud (xyz + colour), wrist RGB, joints | rigorous **225 / 350**; 90 / 100, 29 / 30 | **Use it** where products stand close (clutter 31) |
| **2** | **`act_base_nodepth`** | ACT (ResNet-18) | scene RGB, wrist RGB | rigorous (6 tests, no camerr) **192 / 300** vs act_pc 182; 87 / 100, 28 / 30 | **Tie with act_pc**: best push (44) and realrobot (43), weak in clutter (17); no depth camera needed |
| 3 | `act_pc_xyz` | same as act_pc | cloud without colour, wrist RGB | rigorous 207; 90 / 100, 30 / 30 | Fallback if colour-to-depth alignment is bad on the real camera |
| 4 | `act_pc_md` | act_pc + modality dropout | as act_pc | rigorous 181 | Best push of the cloud models (28), clutter 3: dropped |
| 5 | `act_pc_depthonly` | ACT + point-cloud encoder | cloud only, no wrist | 92 / 100, 28 / 30; rigorous 162 | Fine on easy tests only: dropped |
| 6 | `dp_pc` | Diffusion + point-cloud encoder | as act_pc | 89 / 100, 28 / 30 | No gain, slow (cloud every step) |
| 7 | `dp_color` | Diffusion (LeRobot) | scene RGB, wrist RGB | 85 / 100, 29 / 30 | Not worth 4 h training |
| 8 | `act_base`, `act_rgbd` | ACT, depth as a picture / 4th channel | RGB + depth picture, wrist | 83 / 100, 28 / 27 of 30 | Depth as a picture does not help |
| 10 | SmolVLA | VLA, 450 M | pictures + text | 30 / 30, 20 / 20 (robot fixed) | 18 x slower; only for spoken / written tasks |
| 11 | PocketDP3 | 3-D diffusion, 1.7 M | cloud | 30 / 30, 17 / 20 (robot fixed) | Stalls outside the trained range |
| 12 | IK + PocketDP3 | IK approach, then PDP3 | cloud + milk finder | 29 / 30, 17 / 20 | Same as PDP3, more parts |
| 13 | old `act_full` / `act_nodepth` | ACT, robot always at one spot | RGB (+ depth picture) | 30 / 30 fixed; **7 / 16 of 30** moved | Overfit to one parking spot |
| 14 | IK + ACT | IK approach, then ACT | RGB + milk finder | 12 / 30, 14 / 20 | Knocks the milk over |
| 15 | `act_wrist` | ACT (ResNet-18) | wrist RGB only, no scene camera | rigorous (6 tests) 54 / 300; base 4 / 50 | Drives into the milk and tips it: not usable alone |

References (not policies): planner with the true milk position 30 / 30; planner with the camera 30 / 30 (robot fixed),
22 / 30 (robot moved), 20 / 30 (hard, moved).

Lessons from the whole comparison:
- **A scene camera is needed:** the wrist picture alone scores 54 / 300 (it can't judge the distance to the milk).
- **Cloud or flat picture depends on the job:** the cloud wins in clutter (31 vs 17), the flat scene picture wins when
  the milk moves (push 44 vs 19) and with real-robot timing (43 vs 35); overall they tie (192 vs 182 of 300).
- **Point cloud + wrist picture + colour is the best mix.** Taking away the wrist picture, the colour, or making the
  model ready to lose them (dropout) each cost most in clutter and with real-robot timing.
- **Colour helps, but only where it matters:** same score as xyz-only on the easy tests, 37 : 19 better (p 0.02) over
  the hard ones (clutter 31 vs 24, all 19 vs 11): it tells the white milk from the red ketchup. On the real robot it
  needs a good depth-to-colour alignment.
- **Easy tests can't separate good models** (all ~90 %); clutter and real-robot timing do.
- **ACT beats Diffusion and SmolVLA here:** as good or better, faster to train and to run (Jetson).
- **Everyone's weak spots:** a milk pushed during the grasp (~20 / 50 for the cloud models; not for `act_base_nodepth`, 44) and a milk knocked over (the model freezes:
  it never saw one). Fix: recovery demos.
- **Record with the robot at different spots:** models trained at one spot fell to 7-16 / 30 when it moved.

## Bugs found on the way (and fixed)

1. **PocketDP3 normalizer (0 / 30 -> 30 / 30).** In the planner demos, the wrist pitch and roll hardly move (roll
   +-0.002 rad). PocketDP3 scales every joint by its range in the data, so a roll of 0.01 rad off became a value ~5
   times outside anything it had seen. The policy then gave a worse command, the error grew, and the arm ran away and
   stalled (roll 0.35 rad). Offline, on recorded data, the predictions looked perfect (< 0.01 rad error). That is why
   this only showed up in the sim. Fix: every joint gets a minimum range (`MIN_RANGE` in `train_pdp3.py`).
2. **Old camera picture when finding the milk (planner camera 22 / 30 -> 30 / 30).** After the camera tilted to look at
   the shelf, the colour picture still showed the view from before the tilt, but the depth was combined with the new
   pose. So the milk was "seen" in the wrong place. Fix: 12 renders before the picture is taken
   (`perception_v0.locate_for`).
3. **"Lifted" with the milk lying across the jaws.** An early test model counted as a success with the milk knocked
   over and held sideways. Fix: success now also needs the milk within 30 deg of upright.
4. **Out of GPU memory when training and testing at the same time.** SmolVLA training uses 10.4 of the 16 GB. The milk
   finder (OWLv2) then could not load, and the first IK + PocketDP3 run failed in every trial before the policy started.
   Not a policy result: it was rerun alone.

## Rating of the first comparison (2026-12-06; replaced by "Ranking of all models" above)

Scores out of 10 for this robot (a Jetson AGX Orin later, real cameras, more products). Success counts the most.

| Rank | Approach | Score | In short |
|---|---|---|---|
| 1 | **ACT only** | **9** | 30 / 30 and 20 / 20, the fastest prediction (14 ms), 4 h training, easy to run. The best choice for now |
| 2 | **SmolVLA only** | **8** | Just as good on success, but 18 x slower per prediction, 450 M parameters, 6 h training. Worth it only if the robot must follow different spoken / written tasks |
| 3 | **PocketDP3 only** | **7** | Perfect in range, small and quick to train, but stalls outside the trained range and was the trickiest to get working (normalizer). Needs a depth camera and point-cloud code on the robot |
| 4 | **IK + PocketDP3** | **6.5** | Same as PocketDP3 alone (29 / 30, 17 / 20) with more parts: the camera milk finder, IK and the hand-over. No gain on this task |
| 5 | **IK + ACT** | **3.5** | Knocks the milk over in about half the trials; the cause is in the handover-trained model (see above) |

**Recommendation:** go on with **ACT, whole move**. The depth picture can be left out on this task (same
results, see Depth); keep it in the recordings, so it can be tried again when the scenes get harder. Keep PocketDP3 as the small-model option and look
again when the tasks get harder (more clutter, other products), where a 3D view may matter more. The "IK first, then
policy" split did not pay off here: the policies learned the easy approach move just as well. It may still be useful
where the approach is long (the base driving to the shelf).

**Limits of this test:** one product, one shelf, sim only, planner demos (very smooth, all alike), 30 + 20 trials each
(a 30 / 30 result means "very likely above ~90 %", not "never fails"). Real leader-arm demos are noisier; the ranking
may change with them.

**Next tests worth doing:** several products in one model; real
leader demos; a faster farthest-point sampling for PocketDP3.

## Files

- Code: `train_pipeline/compare_v0/` (`run_all.sh` = the whole run; `evals_round2.sh`, `evals_round3.sh`,
  `evals_round4_hard.sh`, `evals_round5.sh`, `smolvla_after.sh`, `retrain_pdp3.sh` = the reruns after the fixes and the
  extra tests; `depth_ablation.sh` = ACT without the depth picture, on `data/lerobot/v0cmp_nodepth`: v0cmp_full's
  data / videos linked, metadata without the depth picture; `run_base.sh` = robot-moved data + old / new ACT tests;
  `run_depth_variants.sh` = `act_rgbd` and `act_pc` on the same data; `run_round7.sh` = the round 7 challengers;
  `run_rigorous.sh` = the rigorous tests, results in `eval/rig_<test>_<model>/` (`MODELS=act_pc_md` for the dropout
  model); `run_replan.sh` = the re-plan test; `run_wrist.sh` = `act_wrist` (wrist camera only, data
  `data/lerobot/v0base_wrist`) + the rigorous tests of `act_wrist` and `act_base_nodepth`).
- **All results in one place:** `results_all.json` (models: rank, type, inputs, training, verdict; every test run with
  its per-trial successes) and `results_all.csv` (one row per test run, opens as a sheet). Rebuild both from the eval
  folders with `python3 train_pipeline/compare_v0/summarize.py` (from the repo root).
- Results: `train_pipeline/outputs/compare_v0/eval/<name>/results.json` + one picture strip per trial
  (`trial_NN.jpg`: scene camera on top, wrist camera below, every 2 s). Logs in `outputs/compare_v0/logs/`.
