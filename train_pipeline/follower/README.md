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
