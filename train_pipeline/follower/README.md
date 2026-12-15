# Follower arm (the real SCARA arm)

Scripts to set up the real follower arm and move it with the leader. Run them in `lerobot_env`.

## Before you start

- Power the follower's servos from their own supply (STS3215 C001: 7.4 V) through the Waveshare board.
- Plug the board's USB into the PC. Find its name with `ls -l /dev/serial/by-id/`. If the leader's and the follower's
  boards show the same name there, use `ls -l /dev/serial/by-path/` instead (that name depends on the USB socket).
- Serial port permission: `sudo chmod 666 /dev/ttyACM0` (or the port's number), after each re-plug.

## 1. Servo ids (new servos only)

```bash
python train_pipeline/follower/setup_ids.py --port <follower port>
```
It asks for one servo at a time (gripper first). Connect only that servo to the board each time.

## 2. Calibrate

```bash
python train_pipeline/follower/calibrate.py --port <follower port>
```
The torque stays off; you move the arm by hand and hold the wrist.
1. Hold the zero pose: everything straight, the upper arm in the middle of its travel, gripper level, jaws closed.
2. Move each joint the way it asks (to the left, tip down, ...). For the gripper, open the jaws fully.
3. It shows the offsets and limits it will write into the servos. Type `y`.
4. Check that the zero pose reads about 0 and each joint turns the right way, then save.

The file goes to `calibration/follower_mono.json`. Commit it: it belongs to this arm.

## 3. Teleop, dry run first

```bash
python train_pipeline/follower/teleop_real.py --leader_port <leader port> --follower_port <follower port> --dry_run
```
The torque stays off. Move the leader and watch the GOAL column: each joint should go the way you move the leader.

## 4. Teleop

```bash
python train_pipeline/follower/teleop_real.py --leader_port <leader port> --follower_port <follower port>
```
The arm first moves slowly (15 deg/s) to the leader's pose, then follows at up to 60 deg/s with half torque
(the wrist pitch gets 90 %: it lifts the gripper and the wrist camera).
Ctrl+C stops it. **Hold the wrist before the torque goes off**: the pitch, roll and gripper drop.

It also stops by itself if a joint gets stuck (more than 25 deg behind for 1 s), a servo gets hotter than 65 C,
the supply drops under 6 V, or the leader can't be read.

Options: `--max_speed 90` (faster), `--torque 70` (stronger), `--keep_torque` (keep holding at the end).

Do not run `lerobot-calibrate` on this arm: it rewrites the offsets this calibration set.

## 4b. Bench test: a loop of poses (no leader)

```bash
python train_pipeline/follower/pose_loop.py --follower_port <follower port> --loops 3
```
The arm moves through a fixed set of poses (reach left / right, curl, look down, roll) and prints how far each joint
is from where it should be. Use it to check tracking, droop, servo heat and cables after a change. Clear the space
around the arm first (the hand reaches about 0.5 m). `--dry_run` only prints the poses; `--speed 30` sets the speed.
Q or Ctrl+C stops it.

## 5. Record demos for a policy (wrist camera + scene camera)

First test of training on the real arm: a fixed table, the object on the left, put it down on the right. The lift
stays where it is (the arm's 6 joints only). Plug the cameras into the PC and find their names:
`ls -l /dev/v4l/by-id/` (use the `...-video-index0` names). Both cameras are USB 2: if one stops giving pictures,
plug them into different USB sockets of the PC (not into one hub).

```bash
python train_pipeline/follower/record_real.py --leader_port <leader port> --follower_port <follower port> \
    --camera /dev/v4l/by-id/<wrist cam> --scene_camera /dev/v4l/by-id/<scene cam> --dataset real_pick_place_v1 --preview
```
The scene camera (on the mast) is optional, but use it: in the sim, ACT with the wrist camera alone drove into the
object and tipped it over (54 / 300), with scene + wrist pictures it was one of the two best (192 / 300).
`--preview` shows both pictures side by side: aim the scene camera so the object, the place spot and the gripper are
all in its picture.
The arm follows the leader all the time. Keys in the terminal:
- **Space**: start recording. Put the object on the left and the arm at the same start pose first.
- **N**: stop and save the episode. **X**: stop and throw it away.
- **Q**: quit.

Tips:
- Record about 50 good demos. Move the object a little each time (about 3 cm around its spot), always the same
  object and the same place spot.
- Start every demo from the same arm pose, move steadily, and end back at that pose.
- Keep the light and the table the same as when you will test.
- The scripts fix the wrist camera's picture settings each time they start (full 1080p view, manual exposure 20 ms,
  gain 40, white balance 4600 K: `CAM_CTRLS` in `real_common.py`), so the colours don't change while the arm moves. If
  the room is much brighter or darker, change the gain there, then keep it the same for recording and testing.
- The scene camera: at the first recording session its own automatic exposure and colour settle for 2 s, then they
  are locked, and saved in `data/lerobot/<dataset>/meta/cameras.json`. Every later session and the policy run use the
  saved values, so the picture stays the same. Set up the light before the first session. To start the scene settings
  over, delete that file (only before recording more: the old demos keep the old look).
- Use the same cameras for the whole dataset: a dataset recorded with the scene camera refuses a session without it
  (and the other way round).
- Tilt the camera so the jaws and the object are both in the picture (about 35 deg down; check with `--preview`).
- Run it again with the same `--dataset` to add more demos later.

### Checklist for each recording session

Before:
- [ ] Servo power on. With a 5 V supply add `--min_volt 5.0` to every command (the scripts stop below 6 V otherwise).
  The leader has its own 5 V supply, and its USB cable goes straight into the PC (not through a hub).
- [ ] Ports: `ls -l /dev/serial/by-id/` (follower and leader) and `ls -l /dev/v4l/by-id/` (cameras). Close the
  Camera app first: it keeps the camera busy.
- [ ] After any repair or rebuild: `teleop_real.py --dry_run`, then a short teleop. Nothing rubs, no cable pulls.
- [ ] Same light as the test will have (curtains, lamps; daylight changes over the day). Nobody walking through the
  scene camera's picture.
- [ ] Tape marks on the table: the object's spot and the place spot. Same object every time.
- [ ] `--preview`: the wrist camera sees the jaws and the object; the scene camera sees the object, the place spot and
  the gripper.

During:
- [ ] Every demo the same way: arm at the start pose, **Space**, start moving within about a second, move steadily,
  grasp firmly, place, go back to the start pose, **N**.
- [ ] Knocked the object over, dropped it, or a jerky move: **X** (a bad demo teaches the bad move).
- [ ] Move the object about 3 cm around its spot (and turn it a little) between demos.
- [ ] Every 10-15 demos: a short pause. Watch the servo temperatures in the status line (the scripts stop at 65 C).
- [ ] After the first 10 demos: run the check (step 5b) once. A problem found then costs 10 demos, not 50.

After: the check (step 5b), then copy the dataset folder somewhere safe (`train_pipeline/data/` is not in git).

## 5b. Check the demos

```bash
python train_pipeline/follower/check_dataset.py --dataset real_pick_place_v1
```
No robot needed. It lists each episode with a problem:
- **BAD**: drop it. Too short, a jump in the commands, a camera that froze or lost pictures, an arm that never moved.
- **CHECK**: look at it. It hit the time limit (finished?), the arm was stuck behind the leader for over a second
  (blocked or too weak), a joint sat at its limit, no grasp seen (the jaws never held the object), a start pose far
  from the others, the picture much darker or brighter than the rest, the arm standing still more than 3 s at the
  start or the end.

At the end it prints a command that writes a copy without the BAD episodes (`real_pick_place_v1_clean`; the original
stays as it is). Train on the copy. Its episodes are numbered again from 0.

To look at a CHECK episode, play it back on the arm (no leader):
```bash
python train_pipeline/follower/replay_real.py --follower_port <follower port> --dataset real_pick_place_v1 --episodes 4,9 --rate 0.5
```
**H** goes slowly to the episode's start pose, **Space** plays it (again to stop), **N** / **P** next / previous
episode, **Q** quits. Start with `--rate 0.5` (half speed). After each episode it prints how far the arm was from the
recorded joints. A few degrees is normal. Much more means the arm is weaker now than while recording (supply, a hot
servo, a loose part) or something was in the way. Put the object back on its spot first: then the arm should pick it
again, which shows that the demo and the arm both work. Without the object the gripper closes further than in the
recording, so its number is large; that is expected.

## 5c. Measure the wrist camera's lens (once)

So the sim's wrist camera looks like the real one (for policies trained or tested in the sim). Print a checkerboard
of 10 x 7 squares, 25 mm each, and tape it flat on a stiff board. Measure a printed square; if it isn't 25 mm, give
`--square` in metres (for example `--square 0.024`).

```bash
python train_pipeline/follower/calib_camera.py --camera /dev/v4l/by-id/<wrist cam>
```
Hold the board in front of the camera (the arm can stay off). When the corners show in colour, press **Space** to
take that view. Take about 20: near and far, tilted every way, the board in every part of the picture, corners too.
Hold it still for each one. **Q** calibrates and saves `calibration/wrist_camera.json`. It prints an error (rms): under
0.5 pixel is good; over 1, take the views again. Commit the file: it belongs to this camera.

## 6. Train

```bash
DATASET=real_pick_place_v1 JOB=real/act_v1 STEPS=40000 train_pipeline/train/train_act.sh
```
About 1.5 hours on this PC.

## 7. Run the policy on the arm

```bash
python train_pipeline/follower/run_policy_real.py --follower_port <follower port> --camera /dev/v4l/by-id/<wrist cam> \
    --scene_camera /dev/v4l/by-id/<scene cam> \
    --checkpoint train_pipeline/outputs/real/act_v1/checkpoints/last/pretrained_model --dataset real_pick_place_v1 --preview
```
It uses the cameras the policy was trained with (it tells you if one is missing). Give `--dataset`: the scene camera
then gets the picture settings it had during the recording. Don't move the scene camera between recording and testing.
No leader needed. Keys: **H** = go slowly to the demos' start pose, **Space** = start the policy (Space again stops
and holds), **Q** = quit. Each run stops by itself after 40 s. It has the same speed, torque and stop rules as the
teleop. Keep a hand near the servo power switch the first few times.

With the 5.4 V test supply, add `--min_volt 5.0` to both scripts.
