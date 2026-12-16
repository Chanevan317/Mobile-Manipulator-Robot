# Final: the commercial robot design v1 (look frozen 2026-12-16)

The look of the product robot, as approved. It's a design and simulation model only: nothing here is built yet.
It moved here from `~/Documents/experiments/commercial_robot_design_v1_2026-12-16`. Don't change the look without asking:
work on a copy.

- **Base:** the EasyMech mecanum chassis inside a 624 x 624 mm rounded shell. Matte black skirt with wheel windows, a teal
  accent line, a black deck ring and a black lidar slot (lidars on the corners). White full-width tote and hood.
- **Torso and arms:** taken from MABEL / OpenArm (see the licence below). Arm links rounded (corner r 28 mm), matte black
  and white. OpenArm gripper. The product still needs **its own arms**.
- **Torso cover:** black waist, white chest with the logo (`assets/gm-logo-icon.png`) as a black inlay, 95 mm wide.
- **Head:** camera bar 180 x 64 x 90 mm (white body, black face, two lenses). It has a work light under the front edge
  (5000 K, always on, aimed 30 deg down) and a glowing blue status ring around the front edge.
- **Head tilt:** joint `head_pitch`, +-30 deg about the head's centre (+ looks down). No pan: the head rides on the torso
  yaw (+-180) and the base turns.
- **Finish:** everything matte. Isaac's URDF import drops the colours on mesh visuals, so `view_final.py` puts them back.

## Files

| File | What it is |
|---|---|
| `final.urdf` | the robot (mesh paths relative to this folder) |
| `body_meshes/`, `mabel_meshes/`, `gripper_meshes/`, `assets/` | its meshes and the logo |
| `view_final.py` | opens it in Isaac Sim |
| `build_urdf.py` | a record of how `final.urdf` was made (its two inputs are not in this repo; see the top of the file) |
| `preview_final.png` | picture |
| `licenses/` | open_mabel's licence files |

Open it in Isaac Sim (from the repo root):

```bash
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python robots/final/view_final.py
```

## Licence of the MABEL / OpenArm parts

The torso, arm and gripper meshes come from open_mabel (https://github.com/robotmabel/open_mabel, commit ddaf996). Its
hardware is under **CERN-OHL-S-2.0** (`licenses/LICENSE-HARDWARE.txt`), which is strongly reciprocal: share changes under the
same licence and keep the credits. Don't use their names or logos for the product.
