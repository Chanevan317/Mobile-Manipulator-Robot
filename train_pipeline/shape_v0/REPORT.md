# Shape-only policy test (shape_v0): results

Done 2026-12-30. Question: can a policy pick objects from a shelf when it sees only **shapes** (an object mask and
depth), with no colour picture? Four models were trained on the same demos and tested the same way.

## Setup (short)

- **Robot:** the mini, right arm only, base fixed. Actions = 6 arm joints + gripper + lift (the lift does the up / down
  moves).
- **Task:** pick one target object from a shelf (height 0.70–0.95 m) among other objects and background clutter, and
  lift it out.
- **What the policy sees:** head camera (Gemini 2) and wrist camera (Gemini 305), each as
  - a mask with 3 levels (target / other objects / nothing), and
  - depth.

  Depth has realistic noise, and the masks have realistic errors (grown / shrunk, shifted, ragged edges, holes, false
  blobs, a stale or missed frame now and then).
- **Picture models** (ACT, Diffusion) get 3 channels per camera: the mask, the depth, and the depth close to the target.
- **Point-cloud models** (DP3, PocketDP3) get one cloud of 1024 points from both cameras, with 256 points on the target.
  Each point is labelled target / other / from the wrist.
- **Demos:** 400 kept planner demos, from 542 tries. Objects are 20–90 g: 10 real store products plus random boxes,
  cylinders, bottles and flat shapes.
- **Tests:** 50 trials with training-type objects, plus 50 with **unseen** objects:
  - half are 5 products never used in training,
  - half are random shapes just outside the training size ranges.

  Every model gets exactly the same 100 trials (same object, place, noise and robot errors).
- **Success:** the object is lifted at least 40 mm, tilted less than 30°, and held for 30 frames, without knocking
  another object more than 3 cm.
- **Reference:** the planner that made the demos, run on the same trials. It knows the objects' true poses.

## Results

| Model | Training objects | Unseen objects | Total | Time per prediction |
|---|---|---|---|---|
| Planner (reference, knows the true poses) | 31 / 50 | 33 / 50 | 64 / 100 | – |
| **Diffusion** | **20 / 50** | **23 / 50** | **43 / 100** | 120 ms |
| DP3 | 6 / 50 | 9 / 50 | 15 / 100 | 470 ms * |
| ACT | 4 / 50 | 7 / 50 | 11 / 100 | 19 ms |
| PocketDP3 | 5 / 50 | 3 / 50 | 8 / 100 | 390 ms * |

\* Most of the DP3 / PocketDP3 time is building the point cloud on each request, not the model itself.

**Same trials, one by one** (trials only one of the two models got right):

| | Training objects | Unseen objects |
|---|---|---|
| Diffusion vs ACT | 18 : 2 | 16 : 0 |
| Diffusion vs PocketDP3 | 19 : 4 | 22 : 2 |
| Diffusion vs DP3 | 16 : 2 | 17 : 3 |
| Diffusion vs planner | 3 : 14 | 1 : 11 |

Every one of these differences is clear: under a 2 % chance of being luck, sign test.

**By object shape** (both test sets together):

| Shape | Planner | Diffusion | DP3 | ACT | PocketDP3 |
|---|---|---|---|---|---|
| flat | 19 / 22 | 14 / 22 | 3 / 22 | 3 / 22 | 3 / 22 |
| cylinder | 6 / 7 | 4 / 7 | 1 / 7 | 1 / 7 | 0 / 7 |
| bottle | 9 / 12 | 5 / 12 | 4 / 12 | 2 / 12 | 1 / 12 |
| round | 19 / 32 | 11 / 32 | 5 / 32 | 3 / 32 | 3 / 32 |
| box | 11 / 27 | 9 / 27 | 2 / 27 | 2 / 27 | 1 / 27 |

Boxes are hard even for the planner (they tip easily when grasped off centre).

**Why they fail** (both test sets together):

| Model | Target knocked over | Ran out of time (15 s) | Knocked another object |
|---|---|---|---|
| Planner | 13 | 11 (plan ended) + 1 no plan | 11 |
| Diffusion | 26 | 18 | 13 |
| DP3 | 30 | 37 | 18 |
| ACT | 38 | 34 | 17 |
| PocketDP3 | 44 | 30 | 18 |

**How the moves look** (median per trial, first 4 s):

| Model | Jerk | Chunk seams | Path | Pauses |
|---|---|---|---|---|
| Planner | 0.2 | – | 3.8 | 52–66 % |
| Diffusion | 70 | 6.2 | 4.4 | 26–31 % |
| ACT | 137 | 7.9–10.1 | 4.9 | 11–14 % |
| DP3 | 179 | 3.4–3.7 | 5.9–7.4 | 1–2 % |
| PocketDP3 | 216–225 | 4.5–5.0 | 7.4–8.1 | 1 % |

What the columns mean:
- **Jerk:** how shaky the commands are.
- **Chunk seams:** the jump where one predicted chunk ends and the next begins, compared with a normal step.
- **Path:** joint distance travelled.
- **Pauses:** time standing still.

Diffusion moves most smoothly and most directly of the four. DP3 and PocketDP3 never stop, but they wander (long
paths). The planner pauses on purpose: it waits for the gripper.

## What went wrong for ACT, DP3 and PocketDP3

They follow the right path, but they are **not precise at the grasp**.

- **Example, trial 0** (the planner picks it, ACT knocks it over): ACT's joints stay within a few degrees of the
  planner's all the way in. But it stops the lift 14 mm too high and pitches the wrist 7° off, then closes the gripper.
  The jaws catch the top of the object and tip it over.
- **PocketDP3 replayed on its own training demos:** about 2° off per joint (up to 25° at the wrist pitch) and 6 mm in
  the lift (up to 25 mm). For 20–90 g objects, a centimetre decides between a grasp and a knock-over.
- **Bugs ruled out:** the training clouds and the clouds the test server builds come from the same code and the same
  steps. The test results show the same picture.

Diffusion is the only one that is precise enough often enough.

## Conclusion

- **Shape-only works, with Diffusion.** It reaches 43 / 100, about two thirds of the planner's 64 / 100, which has the
  true poses. It does **as well on unseen objects as on training ones** (23 vs 20): masks and depth carry over to new
  products and shapes.
- **Ranking:** Diffusion first by a wide margin. Then DP3, ACT and PocketDP3, all weak and close together.
- **This is different from the earlier milk test** (compare_v0, colour pictures, one carton), where ACT was best. Here
  the objects are small and varied, the input has no colour, and precision at the grasp matters more. Diffusion handles
  that better than ACT's averaged chunks.
- **Cost:** Diffusion needs about 120 ms per prediction (DDIM 10 steps) and about 4 h of training on one GPU.

## Next steps, if we continue

1. **More demos for Diffusion** (400 → 800–1000). Its failures are still mostly knock-overs at the grasp.
2. **Better demos:** the planner itself fails 36 / 100 here. Boxes tip when grasped off centre, so a better grasp rule
   in the planner would also improve the policies.
3. **Re-plan more often near the object** (shorter executed chunks), so small errors get corrected before the jaws close.
4. **Size-coded mask grey:** deferred. Only worth trying if the failures turn out to be grip-width ones. They are mostly
   height / angle errors, so it is not the first thing to try.

## Files

- Code: `train_pipeline/shape_v0/` (record, convert, train_dp3, policy_server, eval, summarize, run_all.sh).
- Results: `outputs/shape_v0/eval/<model>_<train|unseen>/results.json` + `paths.npz`, and `outputs/shape_v0/summary.json`.
- Logs: `outputs/shape_v0/logs/`.
- Data:
  - `train_pipeline/data/raw/shape_v0` (raw, 2.3 GB),
  - `train_pipeline/data/lerobot/shape_v0` (3.9 GB),
  - `train_pipeline/data/pc/shape_v0.zarr` (1.6 GB).
