# Pedals and buttons for the mini leader: proposal (2026-12-22)

Status: **decided (2026-12-24): all bought ready-made.** First design (2026-12-23: FS-1 pedals on a printed tray, GX12
into the case, case buttons / light / buzzer, printed e-stop box) was dropped by the user as too many parts to buy (in
git 4b3e098). Now: 4 **USB foot pedals** (keyboard type, into the PC; HOLD, EPISODE | LIFT DOWN, LIFT UP) and a **boxed
22 mm e-stop** with 2 NC contacts cutting both 7.5 V supply lines. Rest / head presets / status on the PC keyboard and
screen. Build: `docs/mini_build/06_leader.md` step 7. Still to write: the PC side (read the pedals, taps / holds, safe
resume). The text below is the original proposal, kept for the reasons.

## 1. What the operator must do while teleoperating

Both hands hold the leader handles for the whole episode. Anything that must happen **without letting go** goes to the
**feet**. Things done between episodes (hands free anyway) can be **buttons on the station**.

| Action | How often | Hands free at that moment? | Goes to |
|---|---|---|---|
| Start / save an episode | 2 × per episode | **No** (the leader must not drop before "save", or the drop is recorded) | foot |
| Throw the episode away and redo it | sometimes | No | foot (same pedal, long press) |
| **Hold**: freeze the follower so you can let go (scratch your nose, fix the scene) | sometimes, mid-task | No | foot |
| Lift up / down | a few times per episode | No | foot |
| Send the follower to its rest pose (break, end of session) | rarely | Yes | station button |
| Emergency stop | hopefully never | whatever | big red button, **cuts servo power in hardware** |
| Head pan / tilt | per task, or automatic | | see 3.7 (no pedal) |
| Base driving | | | out of scope for now |

## 2. What others do (research)

- **Surgical robots (da Vinci):** a pedal tray under the console. The **clutch pedal** lets the surgeon reposition
  the masters without moving the instruments: exactly our "hold". Camera control is also a pedal. The surgeon's hands
  never leave the masters. ([dVRK pedal docs](https://dvrk.readthedocs.io/main/pages/setup/Classic/modifications/pedals/original.html),
  [UCSF guide](https://surgicalskillslab.ucsf.edu/sites/default/files/surgery_ucsf_edu/COMPLIANT_Intro_to_Robotic_Surgery_Simulation.pdf))
- **LeRobot recording:** keyboard keys: → = end and save the episode, ← = throw it away and redo, Esc = stop the
  session. On Linux the keys only work with a display (pynput). ([LeRobot docs](https://huggingface.co/docs/lerobot/il_robots))
  Our pedal does the same thing without a keyboard.
- **GELLO:** keyboard only (s = start saving, q = stop). ([gello_software](https://github.com/wuphilipp/gello_software))
- **ALOHA / Mobile ALOHA:** fixed-length episodes started by a script; teleop starts when the leader gripper closes.
  The base is driven separately. ([Mobile ALOHA README](https://github.com/MarkFzp/mobile-aloha), [Trossen docs](https://docs.trossenrobotics.com/aloha_docs/operation/data_collection.html))
- **Teleop clutch pedals are sold** for exactly this ("hands stay on the leader, take / give control with the foot").
  ([Knoxlabs](https://www.knoxlabs.com/products/clutch-pedal-teleop-control))
- **Buttons in the handle** exist on some leaders (Echo: start / stop on the handle). **Not proposed here:** pressing a
  button pushes the handle, so the follower jerks and the jerk is recorded, and the wires would have to pass all 7
  joints. Our handles stay buttons-free.
- **Long wires to a microcontroller pin** pick up noise and cause false presses with only the weak internal pull-up.
  The usual fix: an external pull-up (1–10 kΩ), a 100 nF capacitor at the pin, a series resistor, and a software debounce.
  ([Arduino forum](https://forum.arduino.cc/t/longer-lead-lengths-cause-random-triggering/703807),
  [EEVblog](https://www.eevblog.com/forum/beginners/protection-from-noise-in-a-long-wire/msg3863054/))

## 3. Proposal (v1)

### 3.1 Four foot pedals on one tray, one cable to the leader

Bought **FS-1 metal momentary foot switches** (the common black or grey "pedal switch", 10 A 250 V, with an NO and an NC
contact). In India about Rs 220–500 each ([Amazon.in](https://www.amazon.in/foot-switch-pedal/s?k=foot+switch+pedal),
[Probots Rs 499](https://probots.co.in/foot-pedal-switch-black-momentary-fs-1.html)). Four of them sit side by side
in a **pedal tray** (a printed or plywood frame with raised ribs between the pedals, so the foot finds them blind):

```
   [ HOLD ]   [ EPISODE ]        [ LIFT DOWN ] [ LIFT UP ]
    left foot                       right foot
```

| Pedal | Tap | Long press (1 s) | Held |
|---|---|---|---|
| HOLD | follower freezes where it is; tap again to resume (see 3.4) | | |
| EPISODE | start recording; next tap = save | throw away + redo (LeRobot ←) | |
| LIFT DOWN / UP | | | lift moves at one fixed speed with a soft start and stop; release = stop |

Why a fixed lift speed and not an analogue pedal: a fixed speed is easier for the policy to copy and gives cleaner
data; the foot cannot hold a steady half-press while you are standing. An analogue rocker (the parked WH148-pot pedal)
can come later if needed.

The 4 switches join in the tray into **one cable** (GND + 4 wires; a 2 m 6-core cable, or a cut Ethernet cable) that
plugs into the leader's case with a **GX12 5-pin** aviation connector (screw-locked, so stepping on the cable does not
pull it out; about Rs 60–90 a pair: [Hubtronics](https://hubtronics.in/gx12-4pin), [Zbotic](https://zbotic.in/?p=216149)).
The cable runs up the post beside the USB cable.

### 3.2 Station buttons

Two **16 mm metal momentary push buttons** (shallow, about 20 mm behind the panel, fit beside the Pico) on the yoke's
top face or on a small printed pod clamped to the post just under the yoke:

| Button | Does |
|---|---|
| REST | follower moves slowly to its rest pose (arms hanging) and the leader is unlinked; press again to relink (3.4) |
| HEAD | next head preset (3.7); only between episodes |

Wired straight inside the case, no connector.

### 3.3 Emergency stop: hardware, not software

A **22 mm red mushroom e-stop with an NC contact** (latching, twist to release), in a small printed box on the desk
within reach. It opens the **7.5 V lines from the two Mean Well supplies to the follower's servo boards**: the servos
lose power whatever the PC or the Pico are doing. Note: without power the arms drop to hanging (their rest pose), so keep
the space below them clear.

Simpler for the very first sessions: plug both supplies into a **power strip with a switch** placed by your hand. It
needs no wiring, does the same job and is less handy.

### 3.4 Wiring and software (on the leader's Pico, which is already there)

- The Pico (I2C uses only GP4 / GP5) gets 6 inputs, for example **GP10–GP15** (4 pedals + 2 buttons), plus
  optionally **GP16 = 1 WS2812 LED** in the lid and **GP17 = a small buzzer**.
- Each input: the switch's **NO** contact between the pin and GND, **4.7 kΩ pull-up to 3V3**, **100 nF** from the pin to
  GND, **1 kΩ** in series from the connector. Pressed = 0. A cut cable reads "not pressed", so the lift stops and
  nothing starts by itself.
- The program reads the inputs every frame (~50 Hz), debounces them (2 equal readings in a row) and adds them to every
  frame it sends: `A <ms> <14 angles> <errors> <buttons>`. Pedals and angles reach the PC in **one stream with one
  timestamp**, so a lift press lines up exactly with the arm motion in the recording. No second USB device, no keyboard
  focus problems.
- At start-up the program reports any input that is already pressed (stuck switch or wiring fault) and the PC refuses
  to start.
- **Safe resume** (after HOLD or REST): the follower moves again only when the leader is close to it (every joint
  within ~5°, gripper within ~10 %), then it blends over 0.5 s. The LED shows which arm is still off.
- The follower also holds if the leader stream stops for more than 0.2 s (unplugged cable, crashed program).
- **Feedback** without looking at the screen: LED colours (green = linked, red = recording, blue = hold, white = rest)
  and short beeps on start / save / discard (LeRobot can also speak these through the PC speakers).
- The keyboard keys stay as a backup.

### 3.7 Head (pan + tilt, the Gemini 2)

Options found:

| Option | How | For | Against |
|---|---|---|---|
| **A. Preset per task** | the HEAD button cycles 3-4 stored poses (e.g. table, low shelf, high shelf); locked while recording | simplest; one steady view is what ALOHA / LeRobot datasets use and what ACT learns best from; the head rides on the lift with the arms, so the arms' work area stays in the same place in the picture at any lift height | an object outside the view stays outside |
| **B. Automatic follow** | the program aims the head at the point between the two grippers (from the follower's joint angles), slowly, with a dead zone so it does not jitter | the operator does nothing; the hands stay in view; the SAME rule runs when the policy drives the robot, so the policy does not have to learn the head | the picture moves, which makes learning somewhat harder; one more thing to tune |
| **C. Operator's head** (AV-ALOHA, Open-TeleVision) | a VR headset tracks your head and moves the robot's head; you watch through the robot's camera | best against things hiding each other (AV-ALOHA: clearly better than fixed cameras in low-visibility tasks) | needs a headset + video streaming; delay causes motion sickness (ViA paper); the policy must learn head motion; too much for v1 |
| D. Pedal / buttons | | | no free foot; steering the head mid-task distracts from the hands |

**Measured (2026-12-22, `robots/mini/checks/check_head_view.py`, Gemini 2 RGB 86 x 55 deg at 16:9, 5 deg margin, gripper
points only, no hiding by the arms).** Work box = 10..40 cm in front of the shoulders, |y| <= 25 cm, 40 cm under to 5 cm
over the shoulder; the camera is only ~0.4 m from it (median), so one view covers a small patch.

| Head | Work box seen | Table level | Middle | Shoulder level (shelf) | Both hands in one picture |
|---|---|---|---|---|---|
| Fixed (best: pan 0, tilt 50 down) | 62 % | 74 % | 84 % | **12 %** | 42 % |
| Tilt presets (pan 0) | per task: | 99 % (tilt 60) | 91 % (tilt 44) | 83 % (tilt 22) | 80 % |
| Pan + tilt (any pose) | 100 % | 100 % | 100 % | 100 % | 87 % |

- **Tilt is needed:** one fixed pose loses shelf-height work; a preset per task fixes it.
- **Pan adds little in front** (both hands 80 -> 87 %), but over the WHOLE reach (arms swung out to the sides) tilt-only
  sees 54 %, pan + tilt 97 %. Keep it (already designed, servo on hand; for active vision later).
- **Use the full 16:9 picture:** the 4:3 mode (63 x 50) sees much less (fixed pose 15 %, tilt presets 37 % of the whole reach).
- The tote behind the column: at best 31 % visible from any head pose: the wrist cameras do the tote.
- **Navigation needs other tilts than work:** work tilts are 44-60 deg down, where the floor shows only from ~0.2-0.6 m
  to 2.5-6 m. At tilt 20-30 the camera sees from ~0.5-1.3 m (lift 0..0.87) out to the horizon.

**Recommendation: A now** (presets = mainly TILT per task, pan 0) (the HEAD button replaces SPARE), **B as a switch** to try once A works (the head angles are
recorded anyway, so both can be compared on the same task), **C later** if occlusion turns out to be the real problem.

### 3.5 Parts and cost (rough, India)

| Part | Qty | About |
|---|---|---|
| FS-1 momentary foot switch | 4 | Rs 900–2,000 |
| GX12 5-pin pair (panel + cable) | 1 | Rs 90 |
| 6-core cable 2 m (or a spare Ethernet cable) | 1 | Rs 0–100 |
| 16 mm momentary metal push button | 2 | Rs 100–300 |
| 22 mm mushroom e-stop, NC, latching (+ printed box) | 1 | Rs 200–400 (or a switched power strip) |
| WS2812 LED + passive buzzer (optional) | 1 + 1 | Rs 50 |
| 4.7 kΩ, 1 kΩ, 100 nF | 6 each | spares |
| Printed: pedal tray (or plywood), button pod, e-stop box | | filament |

**Total about Rs 1,500–3,000.**

### 3.6 Alternative: buy a USB 3-pedal "keyboard" foot switch

Sold ready to use (PCsensor and similar; in India about Rs 2,000–10,400:
[Amazon.in](https://www.amazon.in/Triple-Control-Shortcut-Combination-Mechanical/dp/B088BK2WLK)). It types keys, so it
works with the keyboard controls with no building at all. Against it: costs more, only 3 pedals (no room for both lift
directions + hold + episode), the key presses come through the OS separately from the leader's frames (timing
mismatch), and on Linux the window has to have keyboard focus. **Not recommended**, but it is the zero-build option.

## 4. Decisions for you

1. Pedal set: **4 FS-1 on a tray** (recommended), fewer pedals, or the USB 3-pedal?
2. Lift: **two on / off pedals, fixed speed** (recommended) or an analogue rocker?
3. Station buttons: **REST + HEAD** on the yoke top or on a post pod?
6. Head: **A preset** now (+ B automatic to try later), or straight to B?
4. E-stop: **mushroom in the 7.5 V lines** or a switched power strip for now?
5. Feedback LED + buzzer: yes / no?

After you choose: CAD for the tray, the button holes / pod and the GX12 hole in the case (checked against the Pico and
the clips), a wiring page in docs/mini_build/06_leader.md, and the Pico program update (inputs in the stream, LED, beeps).
The PC-side recording program (hold, resume, lift) comes with the follower software.
