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
The arm first moves slowly (15 deg/s) to the leader's pose, then follows at up to 60 deg/s with half torque.
Ctrl+C stops it. **Hold the wrist before the torque goes off**: the pitch, roll and gripper drop.

It also stops by itself if a joint gets stuck (more than 25 deg behind for 1 s), a servo gets hotter than 65 C,
the supply drops under 6 V, or the leader can't be read.

Options: `--max_speed 90` (faster), `--torque 70` (stronger), `--keep_torque` (keep holding at the end).

Do not run `lerobot-calibrate` on this arm: it rewrites the offsets this calibration set.

## 5. Record demos for a policy (wrist camera)

First test of training on the real arm: a fixed table, the object on the left, put it down on the right. The lift
stays where it is (the arm's 6 joints only). Plug the wrist camera into the PC and find its name:
`ls -l /dev/v4l/by-id/` (use the `...-video-index0` one).

```bash
python train_pipeline/follower/record_real.py --leader_port <leader port> --follower_port <follower port> \
    --camera /dev/v4l/by-id/<wrist cam> --dataset real_pick_place_v1 --preview
```
The arm follows the leader all the time. Keys in the terminal:
- **Space**: start recording. Put the object on the left and the arm at the same start pose first.
- **N**: stop and save the episode. **X**: stop and throw it away.
- **Q**: quit.

Tips:
- Record about 50 good demos. Move the object a little each time (about 3 cm around its spot), always the same
  object and the same place spot.
- Start every demo from the same arm pose, move steadily, and end back at that pose.
- Keep the light and the table the same as when you will test.
- The scripts fix the camera's picture settings each time they start (manual exposure 10 ms, gain 50, white balance
  4600 K: `CAM_CTRLS` in `real_common.py`), so the colours don't change while the arm moves. If the room is much
  brighter or darker, change the gain there, then keep it the same for recording and testing.
- Tilt the camera so the jaws and the object are both in the picture (about 35 deg down; check with `--preview`).
- Run it again with the same `--dataset` to add more demos later.

## 6. Train

```bash
DATASET=real_pick_place_v1 JOB=real/act_v1 STEPS=40000 train_pipeline/train/train_act.sh
```
About 1.5 hours on this PC.

## 7. Run the policy on the arm

```bash
python train_pipeline/follower/run_policy_real.py --follower_port <follower port> --camera /dev/v4l/by-id/<wrist cam> \
    --checkpoint train_pipeline/outputs/real/act_v1/checkpoints/last/pretrained_model --dataset real_pick_place_v1 --preview
```
No leader needed. Keys: **H** = go slowly to the demos' start pose, **Space** = start the policy (Space again stops
and holds), **Q** = quit. Each run stops by itself after 40 s. It has the same speed, torque and stop rules as the
teleop. Keep a hand near the servo power switch the first few times.

With the 5.4 V test supply, add `--min_volt 5.0` to both scripts.
