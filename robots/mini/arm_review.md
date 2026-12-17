# Mini arm: will it work in real life? (review, 2026-12-17)

Short answer: **yes, with the STS3215 C001 (7.4 V) on all 14 arm joints**, after the fixes below. The shoulder roll
needed a 2:1 gear for that (v17): driven directly it needed up to 107 % of a C001's stall.
The print files and the build guide are in [`CAD/mini_arm`](../../CAD/mini_arm/README.md).

## Problems found in the sim model (v15) and fixed in the print CAD (v16)

1. **Gears on the wrong servo face.** The STS3215's cable-socket face is a free-spinning idler; the driven output is
   the other face. v15 put the 20 T pinions on the socket face: nothing would have turned. Now the shoulder and elbow
   servos are turned over.
2. **No room for the cable plugs.** v15's forks sat 3.8 mm over the socket face (plug 3.5 mm + ~5 mm to bend the wire).
   Now: the leader arm's fork (idler prong on an 8 mm boss), which works on the printed leader.
3. **Fork cheeks did not touch the horn** (22.5 mm from the servo centre, the disc is at 18.7). Now the output prong
   sits flat on the horn.
4. **Gears / hubs not held.** Now: keys on a hollow hub, collar + screwed ring, bearing seats with lips.
5. **Upper arm too soft** (first FEA: 1.5 mm sag at normal load, crash SF 1.1). Now 0.7-0.96 mm, crash SF 2.2.
6. **Shoulder range vs one servo turn.** -150..30 with 2:1 needed exactly 360° of servo. Now -145..25.
7. **Shoulder roll too weak for the C001** (the user has only C001 / C044 / C046). v17: 2:1 gear (pinion on the servo,
   40 T sector on the upper arm), upper arm on 2 x 6808; roll axis 7 mm further out, elbow to -110°.

## Checks

- Collisions (`check_arm.py`): zero pose, every joint over its range with the gears turning, 96 + 400 combinations.
  The only contacts (7 / 400) are wrist poses with the elbow fully bent (-110°) AND the wrist pitched -100° (the hand curls into the
  torso): a planner limit, not a design fault. Exact numbers: see the `CAD/mini_arm` README.
- Strength (`fea_arm.py`, PETG assumed): normal-load safety factor ≥ 7.8 on every part, 50 N crash on the stretched hand
  ≥ 2.9. Shoulder block (torso): ≥ 20 / 2.4.
- Torque (`torque_scan.py`, 200 g in the hand, gravity, C001): every joint ≤ 63 % of its stall (shoulder roll 53 %).
- Print: every part fits the A1; largest 146 x 66 x 70 mm (upper arm).

## Risks left (watch these on the first build)

- **Gear backlash.** Printed m1.5 gears with 0.2 mm play: about 0.5° at the joint, 3-4 mm at the hand. Fine for
  teleop / ACT (the policy sees the camera), not for blind precision. If it matters: shim the servo toward the gear.
- **Clamp walls are thin** (~2 mm over the servo case). They carry no big load (the horns carry it), but crack if
  over-tightened: M2 screws snug only.
- **Gear teeth:** set the torque limits in the `CAD/mini_arm` README (65 % on the 3 geared joints, gripper 40 %).
- **Cables:** the two hops through the hollow pitch / elbow hubs need 30 cm cables; roll → elbow (through the roll pin)
  is tight on 20 cm; the rest fit the stock 20 cm.
- **Software:** the geared joints run backwards at 2:1 (joint = -(servo - zero) / 2); LeRobot assumes 1:1.
- **Masses** are estimates (servos 55 g, PLA 0.781 g/cm3): weigh the parts.
