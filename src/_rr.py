
import sys
sys.path.insert(0, r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/src")
import mujoco, numpy as np
from PIL import Image
from biobuzz_sim.physics.mj_match import MjMatch
m = MjMatch(seed=0, visuals=True) if False else MjMatch(seed=5, use_gui=False, visuals=True)
m.build()
r = mujoco.Renderer(m.model, height=400, width=560)
cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 2.2, -20, 0
cam.lookat[:] = [-0.32, 0.0, 1.2]
r.update_scene(m.data, camera=cam)
r.scene.flags[mujoco.mjtRndFlag.mjRND_CULL_FACE] = 0
Image.fromarray(r.render().copy()).save(r"D:/UsingData/DataOnlyInEnglish/DSH/biobuzz-sim/_rnd.png")
print("OK")
