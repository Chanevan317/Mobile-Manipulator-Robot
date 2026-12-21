# Mini leader arms v1: print files

Two leader arms for teleoperating the mini robot: you move a leader by hand and the follower arm copies it, joint by joint.
Made by `robots/mini/export_leader.py` from `robots/mini/leader_cad.py`. Do not edit the STL files by hand: change the code
and run `python export_leader.py` again (from `robots/mini`). `build_leader.py` makes the sim model (`leader.urdf`) from the same
parts, `view_leader.py` shows it in Isaac Sim next to the robot, and `leader_ergo.py` checks how comfortable it is for a person.

![preview](preview_mini_leader.png)

## How it works

- **A 1:1 copy of the follower arm.** The joints sit in the same places, turn about the same axes and have the same limits
  and names. So each leader angle is sent to the follower as it is, with no conversion (like GELLO and the OpenBot leader).
- **No servos.** Each joint is a printed *knuckle*: a peg (spigot) turns in a cup. A small magnet sits in the peg's tip,
  and an **AS5600** board sits behind the cup's 1 mm floor, under the magnet. It reads the angle (12 bit, 0.09°).
- **Friction you can set.** Two M3 × 10 screws go through the cup wall. Their tips ride in a groove round the peg: they
  hold the peg in, and turning them in a little makes the joint stiffer. Set it so the arm stays where you let go.
- **The gripper is a squeeze handle.** It is the follower's own twin claw: the same two parallelograms and the same
  pair of gear sectors, so the leader's gripper angle equals the follower's. The AS5600 reads crank_a. Each claw finger
  carries a **bar** (14 × 22 mm, 126 mm long) running crosswise under the gripper. Wrap your 4 fingers round one bar and
  put your thumb and palm on the other: **squeeze to close**, relax to open. Your forearm then lies along the leader's
  hand, so your wrist stays fairly straight.
  - The bars stick out on **one side only**, the front-plate side. That is the end that points **up** when the jaws
    point forward, so you never hold the leader from below its wrist. For grasps from above the bars lie flat.
  - Closed, the bars are 46 mm across their outer faces; fully open, 90 mm. The two finger parts touch at exactly
    closed (that is the closed stop).
  - **Return spring:** one rubber band or small O-ring per side, from the post on the back of each finger to the post on
    the hand's ear above it. It opens the gripper when you relax. Pick a band that opens it gently (about 1 N at the
    bar); to hold an object, keep a light squeeze.
- **Station:** a yoke holds both shoulders and clamps onto a 2020 post at any height. The post stands on a foot that you
  clamp to the desk's near edge (it overhangs the edge by 5 cm). The electronics box (1 Raspberry Pi Pico + 2 TCA9548A
  I2C switches, one per arm) sits low on the front of the post.

## How to stand (checked with `leader_ergo.py`)

**Stand** at the desk, close to the post (your chest about 3 cm from the yoke). Set the yoke so the leader's shoulders are
about **16 cm below your shoulders**; they are then about 16 cm in front of yours. Your arms hang mostly down with the
elbows low, and your wrists stay fairly straight.

- Sitting at a normal 0.75 m desk does not work well. The leader then has to sit higher than your shoulders (its hands
  reach 34 cm below its shoulders, so it needs that much room above the desk), and your wrists bend 40–70°.
- The yoke clamp gives ±4 cm of height. Beyond that, cut the post: length = 570 mm + (your standing shoulder height in mm −
  1420).
- Work in sessions of about 20 minutes with short breaks, as with any leader arm.

What the check found for an average adult (wrist bend: below 15° good, above 45° tiring; upper arm raised: below 20°
good, above 45° tiring), 60 test grasps, never holding the bars from below the wrist (the end held points at most 15°
down):

| Grasp | Wrist bend (median) | Upper arm raised (median) | No comfortable hold |
|---|---|---|---|
| From above (jaws down) | 40° (31 % of grasps over 45°) | 39° | 18 % |
| From the side (jaws forward) | 31° (26 % over 45°) | 32° | 10 % |

Grasps from the side are much better than with the old finger rings (wrist 47°, upper arm 48°, 29 % needed a lean).
Grasps from above lost a little: with the rings the wrist was at 24°, but the forearm was turned 61° palm-down.

## What to print (Bambu A1: every part fits)

Material: **PLA+**, except the two cranks with the gear sectors: **PETG** (only gears are PETG). Same profile as the arm
(0.2 mm, 4 walls, 15 % infill). The files are already turned to the side with the least support; keep them as they are.

| Folder | Parts | Notes |
|---|---|---|
| `print_ready_stl/left_arm/links/` | 01 shoulder, 02 upper_arm, 03 forearm, 04 forearm_lower, 05 wrist, 06 hand, 07 front_plate, 10–11 rockers, 12 finger_a, 13 finger_b (each with its bar) | the right arm's files are its mirror image |
| `print_ready_stl/left_arm/gears/` | 08 crank_a, 09 crank_b | PETG |
| `print_ready_stl/right_arm/...` | the same, mirrored | |
| `print_ready_stl/station/` | 01 yoke, 02 foot, 03 ebox, 04 ebox_lid | once |

Sizes, support area and volume per part: `print_list.csv`. About 250 cm³ per arm and 320 cm³ for the station
(roughly 0.7 kg of PLA+ in total).

## What to buy (`fasteners.csv` has the full list)

- 14 × AS5600 module (23 × 23 mm) + 14 × 6 × 2.5 mm diametric magnets (often sold together).
  **Measure your AS5600 board before printing**: the pocket is 23.6 mm square (`AS_W` in `leader_cad.py`).
- 1 × Raspberry Pi Pico, 2 × TCA9548A, thin 4-core cable (about 1 m per sensor).
- 46 × M3 heat-set inserts and M3 screws: 24 × M3 × 10, 6 × M3 × 20, 4 × M3 × 8, 8 × M3 × 16, 4 × M3 × 6.
- 4 rubber bands or O-rings (about 12–15 mm inside diameter; buy a mixed pack and try).
- 1 × 2020 extrusion, 570 mm. 1 × M5 × 12 (tap the bottom end of the post M5), 4 × M5 × 10 + drop-in T-nuts.
- 2 × C-clamps.

## Build order (one arm)

1. Melt in the inserts: 2 in each cup's bosses, 5 in the hand's rear plate, 2 in each finger's rear cheek.
2. Press a magnet into each peg tip (and the front stub of crank_a). Glue the AS5600 boards into their pockets, chip side
   against the floor, wires out through the slot.
3. Join the links from the shoulder out: peg into cup, then the 2 M3 × 10 screws until they touch the groove; back them
   off a little until the joint turns with light friction.
4. Gripper: crank_a's back stub into the rear plate, crank_b and the rockers on M3 × 20 pins. Mesh the gear teeth in
   the closed position (both cranks leaning slightly inward). Then the front plate (M3 × 8 into the 2 posts), then the
   fingers on M3 × 16 pins.
5. Return bands: hook one band over each finger's back post and the post on the hand's ear above it. Squeeze and let go
   a few times: the gripper should open by itself, without snapping.
6. Station: tap the bottom end of the 2020 post M5 and screw the foot on (M5 × 12). Slide the yoke over the top and clamp
   it with 2 × M5 × 10 into T-nuts in the post's back slot. Fix the box low on the post's front (2 × M5 × 10 + T-nuts).
   Clamp the foot to the desk's near edge.

## Checks done (2026-12-21)

- Kinematics: the leader's hand frame equals the follower's in 1,000 random poses; all 24 joints (arms + grippers) have
  the follower's axes, tilts and limits.
- Gripper: no part touches another over the whole stroke (gear sectors, bars, ears and band posts). The band shortens
  from 37 mm to 15 mm (post to post) as the gripper opens, so it pulls it open over the whole stroke.
- The arm never touches the yoke, post, foot or box (300 random poses within the joint limits).
- Comfort (`leader_ergo.py`, `handle_score`): a model of an adult arm and hand holds the bars (4 fingers on one, thumb
  and palm on the other, the hand may sit up to 30° diagonal on them). For each test grasp it tries every way the leader
  can reach it (including the gripper turned 180°) and picks the most comfortable arm position that does not run into
  the leader, the station or the desk. Results are in the table above.
- Isaac Sim (`view_leader.py`): the follower follows the leader within 3.2°. A standing operator holding the bars reaches
  every frame of the demo.
- Not checked yet: the real fit of the peg in the cup (0.2 mm play), the friction screws, the band force, how the bars
  feel in the hand, and the AS5600 readings. Print one knuckle and the gripper of one arm first and try them before
  printing the rest.
