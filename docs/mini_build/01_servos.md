# 1. Servos: IDs and a first check

Do this before any servo goes into a part. New STS3215 servos all come with ID 1, so each one must get its own ID
while it is alone on the bus.

## What you need

- 14 × STS3215 **C001** (arms) + the **C046** (head pan) and **C044** (head tilt).
- One Waveshare Bus Servo Adapter (A) + its Mean Well GST60A07-P1J supply (7.5 V) + a USB-C cable to the PC (any of
  the three boards works for setting IDs).
- A short servo cable (the 20 cm ones from the servo boxes).
- `robots/mini/tools/servo_setup.py` (run from `robots/mini`, in `env_isaaclab` or `lerobot_env`).

## IDs

Each arm has its own board, so both arms use IDs 1–7. The head's two servos have their own (third) board, IDs 8 and 9.

| ID | Joint | Servo |
|---|---|---|
| 1 | shoulder pitch | C001 |
| 2 | shoulder roll | C001 |
| 3 | elbow | C001 |
| 4 | forearm roll | C001 |
| 5 | wrist pitch | C001 |
| 6 | wrist pan | C001 |
| 7 | gripper | C001 |
| 8 | head pan (head board) | C046 |
| 9 | head tilt (head board) | C044 |

**Label every servo** with a marker or tape (L3 = left elbow, R5 = right wrist pitch, ...). They look identical.

## Steps

1. Plug the board into the PC by USB and power it from the Mean Well supply. Find its port:
   `ls /dev/serial/by-id/` (it is usually `/dev/ttyACM0`). If you get "permission denied":
   `sudo chmod 666 /dev/ttyACM0` (after each reboot), or once `sudo usermod -aG dialout $USER` and log in again.
2. Plug in **one** servo. Give it its ID, for example the left elbow:

   ```bash
   python tools/servo_setup.py --port /dev/ttyACM0 setid 3
   ```

   It refuses if more than one servo answers. Unplug that servo, label it, and do the next one.
3. Check all 7 (or 9) of one arm together: chain them with the short cables and run

   ```bash
   python tools/servo_setup.py --port /dev/ttyACM0 scan
   ```

   Every ID must answer once. If one is missing: check its cable; if two share an ID, only one of them answers (redo
   step 2 for it).
4. Turn everything off: `python tools/servo_setup.py --port /dev/ttyACM0 off`.

## Build positions (used later)

Some steps say "hold the servo at its build position". That means:

```bash
python tools/servo_setup.py --port /dev/ttyACM0 build elbow
```

The servo turns slowly to its build position and holds it while you fit the gear or horn, with the joint at its
**zero pose**: arm hanging straight down, forearm straight, jaws closed. Afterwards, check it:

```bash
python tools/servo_setup.py --port /dev/ttyACM0 watch elbow
```

Torque goes off. Move the joint by hand over its whole range and read the screen:

| Joint | Moving it this way must make the number go **down** |
|---|---|
| shoulder pitch | arm swung back |
| shoulder roll | arm swung in, toward the body |
| elbow | forearm swung back |
| gripper | jaws closing |

The number must also never jump between about 0 and about 4095. If it goes **up** instead, or jumps: take the gear
(or crank) off, run `build <joint> --other`, and fit it again. The other joints (forearm roll, wrist pitch, wrist pan,
head) simply sit in the middle of their turn (2048), and any direction is fine.

Why: a geared joint turns its servo twice as far as the joint moves, so the servo needs most of its turn. If the gear is
meshed at the wrong end, the joint would cross the servo's 0 / 4095 point and turn the long way round.
