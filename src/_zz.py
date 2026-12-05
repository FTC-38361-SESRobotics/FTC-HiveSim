
import sys
sys.path.insert(0, r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/src")
import mujoco, numpy as np
from PIL import Image
from biobuzz_sim.physics.mj_match import MjMatch
m = MjMatch(seed=5, use_gui=False, visuals=True) if False else MjMatch(seed=0, visuals=True, field_collision=True, with_robots=False)
m.build()
r = mujoco.Renderer(m.model, height=520, width=760)
cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 1.8, -12, -60
cam.lookat[:] = [-0.32, 0.0, 1.2]
r.update_scene(m.data, camera=cam)
r.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
Image.fromarray(r.render().copy()).save(r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/_s.png")
print("OK")
