# Mini: the small robot to build now

A small two-arm robot we can build now, mostly 3D printed with a few metal parts.
It moved here from `~/Documents/experiments/mini_v0_2026-12-16`, where the older builder versions are still kept.

- **Base:** the bought EasyMech mecanum chassis. The electronics box on it holds the Jetson AGX Orin, the drivers and the
  battery.
- **Lift:** our real C-Beam XLarge, on a 4040 post.
- **Torso:** a printed shell on the carriage, open at the front. Inside: the 2 shoulder blocks, the Waveshare servo board, a
  USB hub and a 24 V → 7.4 V DC-DC. Power (24 V) and one USB come up the lift in a drag chain.
- **Arms (2 x 6 joints + gripper, every joint an STS3215):**

  | Joint | Drive |
  |---|---|
  | shoulder pitch | 2:1 printed gears, 2 x 6808 bearings, in the torso |
  | shoulder roll | servo direct |
  | elbow pitch | 2:1 printed gears, 2 x 6808 bearings |
  | forearm roll | servo direct, in the middle of the forearm |
  | wrist pitch | servo direct |
  | wrist pan | servo direct |
  | gripper | rack and pinion |

  Reach from the shoulder axis to the gripper point: 0.422 m.
- **Head:** an Orbbec Gemini 2 on pan (on the torso top) + tilt.

Masses are estimates: PLA at 0.781 g/cm3 effective, servos 55 g.

## Files

| File | What it does |
|---|---|
| `build_mini.py` | builds the robot: writes `mini.urdf` and `meshes/` (about 1 min) |
| `view_mini.py` | opens it in Isaac Sim (fixed base, a set pose) |
| `check_mini.py` | full check, slow (~17 min): masses, print sizes, torques, joint sweeps, cable runs |
| `check_quick.py` | quicker: masses, joint sweeps, torso inside, arm against torso |
| `check_chain.py` | drag chain and cables against the robot at 4 lift heights |
| `torque_check.py mini.urdf` | gravity torques with the arm stretched forward |
| `torque_scan.py mini.urdf [payload_kg] [n]` | gravity torque of every arm joint over random poses |
| `print_list.py` | every printed part's size and mass against the Bambu A1 bed |
| `fea_shoulder_block.py` | voxel FEA of the shoulder block -> `fea_shoulder_block.png` |

Run everything from this folder with the `env_isaaclab` conda env, for example:

```bash
conda run -n env_isaaclab python build_mini.py
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python view_mini.py
```

In the joint sweeps, the gear teeth always show small overlaps. That's expected: the sweep turns the big gear but not the
small one. Without the gears, every joint is clear over its range. The elbow's first real contact is at -120 deg; its
limit is -115.
