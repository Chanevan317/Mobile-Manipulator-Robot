"""Domain randomisation for record_sim.py --dr and the policy comparison's eval (train_pipeline/compare_v0), 2026-12-04
(user: "apply Domain Randomization as much as you can"). Import after the scene is loaded.

    DRS = DomainRand(task, items, PP)
    attrs = DRS.episode(rng, tilt)        # once per episode, before the pick: lights, floor, camera tilt
    DRS.others(name, rng)                 # at 'pick_chosen': nudge every OTHER product (distractors)

What it changes (the target product's own jitter stays record_sim's --product_xy / --product_yaw):
    lights     each light on its own: intensity x0.4 .. 1.6 of its original, colour temperature 3000 .. 7000 K
    floor      colour: a grey 0.25 .. 0.80 with a +-0.08 tint per channel
    shelf      colour tint of every visible shelf mesh (displayColor multiplier 0.7 .. 1.3 per channel: the SimReady
               asset's MDL materials ignore it, so this only shows where they don't; kept off: see SHELF_TINT)
    camera     scene camera pitch = tilt +-3 deg (the policy sees a slightly different view each episode; the point
               cloud is moved into the robot frame with the real pose, so the point-cloud policies don't see it)
    others     the other products on the shelf +-1 cm, +-5 deg about their resting spot
Image noise / colour jitter and depth noise are added at training time (augmentation), not here.
"""
import math

import numpy as np
import omni.usd
from pxr import Gf, Sdf, UsdLux, UsdShade

import sim_common as SCM


class DomainRand:
    def __init__(self, task, items, PP):
        self.task, self.items, self.PP = task, items, PP
        stage = omni.usd.get_context().get_stage()
        self.lights = []
        for prim in stage.Traverse():
            if prim.HasAPI(UsdLux.LightAPI) and prim.IsActive():
                L = UsdLux.LightAPI(prim)
                a = L.GetIntensityAttr()
                if a and a.Get() is not None:
                    self.lights.append((L, float(a.Get())))
        self.floor = None
        for prim in stage.Traverse():
            if str(prim.GetPath()).endswith('/looks/floor/shader'):
                self.floor = UsdShade.Shader(prim).GetInput('diffuseColor')
        self.pitch = task.idx.get('scene_camera_pitch')
        print(f'domain randomisation: {len(self.lights)} lights, floor {"found" if self.floor else "NOT found"}, '
              f'camera pitch joint {"found" if self.pitch is not None else "NOT found"}', flush=True)

    def episode(self, rng, tilt):
        out = {}
        sc, kel = [], []
        for L, v0 in self.lights:
            s = rng.uniform(0.4, 1.6); k = rng.uniform(3000.0, 7000.0)
            L.GetIntensityAttr().Set(v0 * s)
            L.CreateEnableColorTemperatureAttr().Set(True)
            L.CreateColorTemperatureAttr().Set(k)
            sc.append(s); kel.append(k)
        out['dr_light_scale'] = sc; out['dr_light_kelvin'] = kel
        if self.floor:
            g = rng.uniform(0.25, 0.80)
            c = [min(1.0, max(0.0, g + rng.uniform(-0.08, 0.08))) for _ in range(3)]
            self.floor.Set(Gf.Vec3f(*c)); out['dr_floor_rgb'] = c
        if self.pitch is not None:
            t = tilt + rng.uniform(-3.0, 3.0)
            self.task.q_goal[self.pitch] = math.radians(t); out['dr_camera_tilt_deg'] = t
        return out

    def others(self, name, rng):
        for n, it in self.items.items():
            if n != name and it.get('role') == 'product' and n in self.PP.MOVABLE and 'rest' in it:
                SCM.jitter_product(n, rng.uniform(-0.01, 0.01), rng.uniform(-0.01, 0.01), math.radians(rng.uniform(-5, 5)))
